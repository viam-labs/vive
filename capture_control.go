package vive

import (
	"context"
	"fmt"
	"os"
	"sort"
	"sync"
	"time"

	datapb "go.viam.com/api/app/data/v1"
	"go.viam.com/rdk/components/sensor"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
	rutils "go.viam.com/rdk/utils"
	"go.viam.com/utils/rpc"
	"google.golang.org/protobuf/types/known/timestamppb"
)

func init() {
	resource.RegisterComponent(sensor.API, CaptureControl,
		resource.Registration[sensor.Sensor, *CaptureControlConfig]{
			Constructor: newCaptureControl,
		},
	)
}

type CaptureControlConfig struct {
	ArmName            string   `json:"arm_name,omitempty"`
	ArmNames           []string `json:"arm_names,omitempty"`
	CameraNames        []string `json:"camera_names,omitempty"`
	GripperNames       []string `json:"gripper_names,omitempty"`
	CaptureFrequencyHz float64  `json:"capture_frequency_hz,omitempty"`

	// Sequence creation. Credentials and part ID default to the VIAM_API_KEY,
	// VIAM_API_KEY_ID, and VIAM_MACHINE_PART_ID env vars the module manager injects.
	DisableSequences bool   `json:"disable_sequences,omitempty"`
	PartID           string `json:"part_id,omitempty"`
	APIKey           string `json:"api_key,omitempty"`
	APIKeyID         string `json:"api_key_id,omitempty"`
}

func (cfg *CaptureControlConfig) arms() []string {
	arms := cfg.ArmNames
	if cfg.ArmName != "" {
		arms = append([]string{cfg.ArmName}, arms...)
	}
	return arms
}

type resourceMethod struct {
	resource string
	method   string
}

func (cfg *CaptureControlConfig) resourceMethods() []resourceMethod {
	var rms []resourceMethod
	for _, armName := range cfg.arms() {
		rms = append(rms, resourceMethod{armName, "EndPosition"}, resourceMethod{armName, "JointPositions"})
	}
	for _, camName := range cfg.CameraNames {
		rms = append(rms, resourceMethod{camName, "GetImages"})
	}
	for _, gripperName := range cfg.GripperNames {
		rms = append(rms, resourceMethod{gripperName, "DoCommand"})
	}
	return rms
}

func (cfg *CaptureControlConfig) Validate(path string) ([]string, []string, error) {
	if len(cfg.arms()) == 0 {
		return nil, nil, fmt.Errorf("%s: arm_name or arm_names is required", path)
	}
	return nil, nil, nil
}

type captureControl struct {
	resource.AlwaysRebuild

	name   resource.Name
	logger logging.Logger
	cfg    *CaptureControlConfig

	// sequenceFn creates the cloud sequence for a finished session. Indirected so
	// tests can observe the window without dialing app.viam.com.
	sequenceFn func(start, end time.Time, tags []string)

	mu            sync.RWMutex
	capturing     bool
	captureFreqHz float64
	task          string
	sessionTags   []string
	sessionStart  time.Time
	// activeHands maps each hand currently holding a grip to that grip's generation.
	activeHands map[string]uint64
}

func newCaptureControl(ctx context.Context, deps resource.Dependencies, rawConf resource.Config, logger logging.Logger) (sensor.Sensor, error) {
	conf, err := resource.NativeConfig[*CaptureControlConfig](rawConf)
	if err != nil {
		return nil, err
	}

	freqHz := conf.CaptureFrequencyHz
	if freqHz <= 0 {
		freqHz = 10.0
	}

	cc := &captureControl{
		name:          rawConf.ResourceName(),
		logger:        logger,
		cfg:           conf,
		captureFreqHz: freqHz,
		activeHands:   make(map[string]uint64),
	}
	cc.sequenceFn = cc.createSequence
	return cc, nil
}

func (cc *captureControl) Name() resource.Name {
	return cc.name
}

func (cc *captureControl) Status(ctx context.Context) (map[string]interface{}, error) {
	return map[string]interface{}{}, nil
}

func (cc *captureControl) Readings(ctx context.Context, extra map[string]interface{}) (map[string]interface{}, error) {
	cc.mu.RLock()
	defer cc.mu.RUnlock()

	freq := 0.0
	var tags []interface{}
	if cc.capturing {
		freq = cc.captureFreqHz
		for _, t := range cc.sessionTags {
			tags = append(tags, t)
		}
	}

	var overrides []interface{}
	for _, rm := range cc.cfg.resourceMethods() {
		overrides = append(overrides, map[string]interface{}{
			"resource_name":        rm.resource,
			"method":               rm.method,
			"capture_frequency_hz": freq,
			"tags":                 tags,
		})
	}

	return map[string]interface{}{
		"overrides": overrides,
	}, nil
}

// handKey extracts the grip owner from a start/stop-capture payload. Callers that
// pass a non-string — the legacy {"start-capture": true} form — collapse onto one
// anonymous owner, preserving single-grip behavior.
func handKey(v interface{}) string {
	if s, ok := v.(string); ok {
		return s
	}
	return ""
}

// gripGeneration extracts the grip generation from a start/stop-capture payload.
// A generation identifies one press-to-release cycle for a hand, so a teardown
// message delayed past the operator's next grip can be recognized as stale and
// ignored rather than ending the new session.
//
// DoCommand values round-trip through protobuf Structs, so a number can arrive as
// float64. Callers that omit "grip" — including the legacy payload form — share
// generation 0.
func gripGeneration(v interface{}) uint64 {
	switch n := v.(type) {
	case uint64:
		return n
	case int64:
		if n > 0 {
			return uint64(n)
		}
	case int:
		if n > 0 {
			return uint64(n)
		}
	case float64:
		if n > 0 {
			return uint64(n)
		}
	}
	return 0
}

// handNamesLocked returns the current grip owners, sorted for stable output.
// Read-only, so an RLock is sufficient.
func (cc *captureControl) handNamesLocked() []string {
	names := make([]string, 0, len(cc.activeHands))
	for n := range cc.activeHands {
		names = append(names, n)
	}
	sort.Strings(names)
	return names
}

// beginSessionLocked opens a capture session. Caller holds mu and has verified
// !cc.capturing — cc.capturing, not the owner-set size, is the authority for
// whether a session is open, so the two can never drift into a state where a new
// session inherits the previous one's tags or start time.
func (cc *captureControl) beginSessionLocked() {
	cc.capturing = true
	cc.sessionStart = time.Now()
	sessionTag := fmt.Sprintf("session:%s", cc.sessionStart.Format("20060102_150405"))
	cc.sessionTags = []string{sessionTag}
	if cc.task != "" {
		cc.sessionTags = append(cc.sessionTags, fmt.Sprintf("cmd:%s", cc.task))
	}
	cc.logger.Infof("capture started: tags=%v freq=%.1fHz", cc.sessionTags, cc.captureFreqHz)
}

// endSessionLocked closes the current session and returns its window so the caller
// can create the sequence outside the lock. It clears activeHands so a desynced
// owner set cannot wedge the next session. Caller holds mu.
func (cc *captureControl) endSessionLocked() (time.Time, []string) {
	start, tags := cc.sessionStart, cc.sessionTags
	cc.capturing = false
	cc.sessionStart = time.Time{}
	cc.sessionTags = nil
	clear(cc.activeHands)
	return start, tags
}

func (cc *captureControl) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	if v, ok := cmd["start-capture"]; ok {
		cc.mu.Lock()
		defer cc.mu.Unlock()

		// Recording the generation lets a stale stop for a previous grip be told
		// apart from the release of the grip currently held.
		cc.activeHands[handKey(v)] = gripGeneration(cmd["grip"])
		if !cc.capturing {
			cc.beginSessionLocked()
		}

		return map[string]interface{}{
			"capturing":    true,
			"active_grips": len(cc.activeHands),
			"active_hands": cc.handNamesLocked(),
			"tags":         cc.sessionTags,
		}, nil
	}

	if v, ok := cmd["stop-capture"]; ok {
		cc.mu.Lock()
		hand, gen := handKey(v), gripGeneration(cmd["grip"])

		// Release the owner only if this stop belongs to the grip we recorded. A stop
		// for an owner we never had is a no-op, so one hand can never end another
		// hand's session; and a stop whose generation has been superseded is a
		// teardown message that arrived after the operator re-gripped, so honouring
		// it would end the new session and silently stop capturing mid-demonstration.
		if cur, held := cc.activeHands[hand]; held {
			if cur == gen {
				delete(cc.activeHands, hand)
			} else {
				cc.logger.Debugf("ignoring stale stop-capture for %q: generation %d, holding %d",
					hand, gen, cur)
			}
		}

		// Another hand is still driving, or no session was open — leave state alone.
		if len(cc.activeHands) > 0 || !cc.capturing {
			resp := map[string]interface{}{
				"capturing":    cc.capturing,
				"active_grips": len(cc.activeHands),
				"active_hands": cc.handNamesLocked(),
			}
			cc.mu.Unlock()
			return resp, nil
		}

		start, tags := cc.endSessionLocked()
		cc.mu.Unlock()

		cc.logger.Info("capture stopped")

		if !cc.cfg.DisableSequences && !start.IsZero() {
			end := time.Now()
			go cc.sequenceFn(start, end, tags)
		}

		return map[string]interface{}{
			"capturing":    false,
			"active_grips": 0,
			"active_hands": []string{},
		}, nil
	}

	if _, ok := cmd["reset-capture"]; ok {
		cc.mu.Lock()
		wasCapturing := cc.capturing
		start, tags := cc.endSessionLocked()
		cc.mu.Unlock()

		// Recovery path: the teleop service can be rebuilt while this sensor stays
		// alive, leaving owners nothing will ever release. The window's provenance is
		// unknown — a phantom sessionStart can be hours stale — so discard it rather
		// than create a garbage sequence. This log line is the leak diagnostic.
		if wasCapturing {
			cc.logger.Warnf("capture reset: discarding in-progress session tags=%v start=%s",
				tags, start.Format(time.RFC3339))
		}

		return map[string]interface{}{
			"capturing":     false,
			"active_grips":  0,
			"active_hands":  []string{},
			"was_capturing": wasCapturing,
		}, nil
	}

	if taskCmd, ok := cmd["set_task"]; ok {
		cc.mu.Lock()
		defer cc.mu.Unlock()

		taskStr, _ := taskCmd.(string)
		cc.task = taskStr
		cc.logger.Infof("task set: %q", taskStr)
		return map[string]interface{}{
			"task": taskStr,
		}, nil
	}

	if _, ok := cmd["status"]; ok {
		cc.mu.RLock()
		defer cc.mu.RUnlock()

		return map[string]interface{}{
			"capturing":            cc.capturing,
			"capture_frequency_hz": cc.captureFreqHz,
			"active_grips":         len(cc.activeHands),
			"active_hands":         cc.handNamesLocked(),
			"tags":                 cc.sessionTags,
			"task":                 cc.task,
		}, nil
	}

	return nil, fmt.Errorf("unknown command: %v", cmd)
}

func firstNonEmpty(vals ...string) string {
	for _, v := range vals {
		if v != "" {
			return v
		}
	}
	return ""
}

// createSequence registers the just-completed teleop window as a sequence in the
// cloud Data API. rdk's app client does not expose sequences, so we dial directly.
func (cc *captureControl) createSequence(start, end time.Time, tags []string) {
	partID := firstNonEmpty(cc.cfg.PartID, os.Getenv(rutils.MachinePartIDEnvVar))
	apiKey := firstNonEmpty(cc.cfg.APIKey, os.Getenv(rutils.APIKeyEnvVar))
	apiKeyID := firstNonEmpty(cc.cfg.APIKeyID, os.Getenv(rutils.APIKeyIDEnvVar))
	if partID == "" || apiKey == "" || apiKeyID == "" {
		cc.logger.Warn("sequence creation skipped: missing part_id/api_key/api_key_id (set via config or VIAM_* env)")
		return
	}

	ctx, cancel := context.WithTimeout(context.Background(), 20*time.Second)
	defer cancel()

	conn, err := rpc.DialDirectGRPC(ctx, "app.viam.com:443", cc.logger,
		rpc.WithEntityCredentials(apiKeyID, rpc.Credentials{
			Type:    rpc.CredentialsTypeAPIKey,
			Payload: apiKey,
		}))
	if err != nil {
		cc.logger.Warnf("sequence creation failed to dial app: %v", err)
		return
	}
	defer func() { _ = conn.Close() }()

	var resources []*datapb.SequenceResourceFilter
	for _, rm := range cc.cfg.resourceMethods() {
		resources = append(resources, &datapb.SequenceResourceFilter{
			ResourceName: rm.resource,
			MethodName:   rm.method,
		})
	}

	resp, err := datapb.NewDataServiceClient(conn).CreateSequence(ctx, &datapb.CreateSequenceRequest{
		PartId:       partID,
		Resources:    resources,
		SequenceTags: tags,
		StartTime:    timestamppb.New(start),
		EndTime:      timestamppb.New(end),
	})
	if err != nil {
		cc.logger.Warnf("sequence creation failed: %v", err)
		return
	}
	cc.logger.Infof("sequence created: id=%s tags=%v window=[%s, %s]",
		resp.GetId(), tags, start.Format(time.RFC3339), end.Format(time.RFC3339))
}

func (cc *captureControl) Close(ctx context.Context) error {
	cc.mu.Lock()
	wasCapturing := cc.capturing
	start, tags := cc.endSessionLocked()
	cc.mu.Unlock()

	// As with reset-capture, no sequence: on every normal path the hands' teardown
	// already sent stop-capture and created it. Reaching here with a live session
	// means something leaked, and createSequence would dial with a 20s timeout
	// against a shutting-down module.
	if wasCapturing {
		cc.logger.Infof("capture control closing: discarding in-progress session tags=%v start=%s",
			tags, start.Format(time.RFC3339))
	}
	return nil
}
