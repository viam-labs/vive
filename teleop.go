package vive

import (
	"bufio"
	"context"
	"encoding/json"
	"fmt"
	"math"
	"os"
	"os/exec"
	"path/filepath"
	"strings"
	"sync"
	"sync/atomic"
	"time"

	"github.com/go-gl/mathgl/mgl64"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/gripper"
	input "go.viam.com/rdk/components/input"
	"go.viam.com/rdk/components/sensor"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/services/generic"
	"go.viam.com/rdk/services/motion"
	"go.viam.com/rdk/spatialmath"

	"vive/survive"
)

func init() {
	resource.RegisterService(generic.API, ViveTeleop,
		resource.Registration[resource.Resource, *TeleopConfig]{
			Constructor: newTeleopService,
		},
	)
}

type HandConfig struct {
	Name            string  `json:"name"`
	Controller      string  `json:"controller"`
	Arm             string  `json:"arm"`
	Gripper         string  `json:"gripper,omitempty"`
	Scale           float64 `json:"scale,omitempty"`
	RotationEnabled *bool   `json:"rotation_enabled,omitempty"`
	PosDeadzoneMM   float64 `json:"pos_deadzone_mm,omitempty"`
	RotDeadzoneDeg  float64 `json:"rot_deadzone_deg,omitempty"`
	SmoothAlpha     float64 `json:"smooth_alpha,omitempty"`
	OutlierPosMM    float64 `json:"outlier_pos_mm,omitempty"`
	OutlierRotDeg   float64 `json:"outlier_rot_deg,omitempty"`
}

type TeleopConfig struct {
	Hz                   int          `json:"hz,omitempty"`
	Hands                []HandConfig `json:"hands"`
	CalibrationDir       string       `json:"calibration_dir,omitempty"`
	CaptureControlSensor string       `json:"capture_control_sensor,omitempty"`
}

func (cfg *TeleopConfig) Validate(path string) ([]string, []string, error) {
	if len(cfg.Hands) == 0 {
		return nil, nil, fmt.Errorf("%s: at least one hand must be configured", path)
	}
	var deps []string
	seenNames := make(map[string]struct{}, len(cfg.Hands))
	for _, h := range cfg.Hands {
		// The capture session's owner set is keyed by hand name, so an empty or
		// duplicated name would let one hand's release end another hand's session.
		if h.Name == "" {
			return nil, nil, fmt.Errorf("%s: every hand must have a name", path)
		}
		if _, dup := seenNames[h.Name]; dup {
			return nil, nil, fmt.Errorf("%s: duplicate hand name %q", path, h.Name)
		}
		seenNames[h.Name] = struct{}{}
		if h.Controller == "" {
			return nil, nil, fmt.Errorf("%s: hand %q must have a controller", path, h.Name)
		}
		if h.Arm == "" {
			return nil, nil, fmt.Errorf("%s: hand %q must have an arm", path, h.Name)
		}
		deps = append(deps, h.Controller, h.Arm)
		if h.Gripper != "" {
			deps = append(deps, h.Gripper)
		}
	}
	// Motion service dependency.
	deps = append(deps, "rdk:service:motion/builtin")
	if cfg.CaptureControlSensor != "" {
		deps = append(deps, cfg.CaptureControlSensor)
	}
	return deps, nil, nil
}

type teleopService struct {
	resource.AlwaysRebuild

	name   resource.Name
	logger logging.Logger
	cfg    *TeleopConfig

	cancelCtx  context.Context
	cancelFunc func()

	hands []*teleopHand

	pollDone chan struct{}

	// controller discovery state
	controllersAssigned bool
	firstControllerSeen time.Time
	serialWaitLogged    bool

	// calibration state (shared across all hands, protected by calibMu)
	calibMu     sync.RWMutex
	calibYaw    float64
	calibSet    bool
	calibDir    string
	lhTransform mgl64.Mat4 // current lighthouse transform (base + optional Z-flip)

	// frameChecked tracks whether pollLoop has verified base station frame orientation.
	frameChecked atomic.Bool

	// surviveMu guards libsurvive access during recalibration/pairing to prevent
	// the poll loop from calling into a destroyed context.
	surviveMu sync.Mutex

	// zFlipApplied tracks whether the Rx(180°) Z-flip correction is currently
	// applied to lhTransform. Used to prevent double-application.
	zFlipApplied bool

	// capture control sensor for data collection during teleop
	captureSensor sensor.Sensor

	// controller health monitoring
	lastLibsurviveRunning bool      // tracks survive.IsRunning() transitions
	pluginPath            string    // cached for auto-restart
	lastRestartAttempt    time.Time // rate-limits restart attempts
	restartAttempts       int       // consecutive restart failures
}

type teleopHand struct {
	name         string
	controller   *viveController
	arm          arm.Arm
	gripper      gripper.Gripper
	motionSvc    motion.Service
	armName      string
	gripperName  string
	scale        float64
	rotEnabled   bool
	firstDataLog bool // true after first successful tracking data logged
	absoluteRot  bool
	armFrameMat  mgl64.Mat4

	// button edge state
	wasGrip     bool
	wasTrackpad bool

	// controller health tracking
	lastStateWasNil bool
	staleCycles     int // consecutive stale→nil cycles without recovery

	// gripper proportional control
	gripperDesired atomic.Int64
	gripperNotify  chan struct{}
	lastGripperPos int
	gripperPosInit bool

	// control state (guarded by stateMu — touched from the control loop, the
	// startControl goroutine, per-frame teleop_move goroutines, teleopStatusLoop,
	// and DoCommand handlers)
	stateMu       sync.Mutex
	isControlling bool
	teleopActive  bool
	captureActive bool
	gripEpoch     uint64

	// startPending is deliberately atomic, NOT stateMu-guarded: its CAS runs on the
	// control-loop thread outside any lock. Do not fold it into the group above.
	startPending atomic.Bool // one startControl in flight per hand

	errorTimeout time.Time
	lastCmdTime  time.Time
	movePending  atomic.Bool

	// session logging
	logFile   *os.File
	logWriter *bufio.Writer
	logMu     sync.Mutex

	// profiling (all atomic — read from profiling_stats DoCommand on arbitrary goroutines)
	frameSeq         atomic.Uint64
	dropCount        atomic.Uint64
	consecutiveDrops atomic.Uint64
	dropsSinceSend   atomic.Uint64
	lastGrpcNanos    atomic.Int64
	ewmaDropRate     atomic.Uint64 // float64 via Float64bits/Float64frombits
	ewmaDzRate       atomic.Uint64 // float64 via Float64bits/Float64frombits

	// dead-zone filtering
	posDeadzone      float64
	rotDeadzone      float64
	lastSentPose     *Pose
	deadzoneFiltered int

	// smoothing state (SLERP for rotation, EMA for position)
	smoothAlpha float64
	smoothState *SmoothState

	// outlier rejection thresholds (0 = disabled)
	outlierPosMM  float64
	outlierRotDeg float64
	outlierStreak int

	// reference capture (on grip press)
	ctrlRefPos      [3]float64
	ctrlRefRotRobot mgl64.Mat4
	calibTransform  mgl64.Mat4
	robotRefPos     [3]float64
	robotRefMat     mgl64.Mat4
	ctrlToArmOffset mgl64.Mat4

	// parent service for calibration access
	svc *teleopService
}

const (
	cmdInterval   = 1 * time.Millisecond
	errorCooldown = 1 * time.Second
)

func newTeleopService(ctx context.Context, deps resource.Dependencies, rawConf resource.Config, logger logging.Logger) (resource.Resource, error) {
	conf, err := resource.NativeConfig[*TeleopConfig](rawConf)
	if err != nil {
		return nil, err
	}
	return NewTeleopService(ctx, deps, rawConf.ResourceName(), conf, logger)

}

func NewTeleopService(ctx context.Context, deps resource.Dependencies, name resource.Name, conf *TeleopConfig, logger logging.Logger) (resource.Resource, error) {
	hz := conf.Hz
	if hz <= 0 {
		hz = 90
	}

	calibDir := conf.CalibrationDir
	if calibDir == "" {
		exePath, err := os.Executable()
		if err != nil {
			return nil, fmt.Errorf("cannot determine executable path: %w", err)
		}
		calibDir = filepath.Dir(exePath)
	}

	cancelCtx, cancelFunc := context.WithCancel(context.Background())

	// Compute plugin path for potential libsurvive auto-restart.
	pluginLib := ""
	if lsDir, err := bundledLibsurvive(); err == nil {
		pluginLib = pluginLibPath(lsDir)
	} else {
		logger.Warnf("bundled libsurvive not found, relying on default plugin search: %v", err)
	}

	svc := &teleopService{
		name:                  name,
		logger:                logger,
		cfg:                   conf,
		cancelCtx:             cancelCtx,
		cancelFunc:            cancelFunc,
		calibDir:              calibDir,
		lhTransform:           BaseLighthouseTransform,
		lastLibsurviveRunning: true,
		pluginPath:            pluginLib,
		pollDone:              make(chan struct{}),
	}

	if err := survive.Acquire(pluginLib); err != nil {
		return nil, fmt.Errorf("failed to initialize libsurvive: %w", err)
	}

	// Load calibration.
	svc.loadCalib()

	// Resolve capture control sensor if configured.
	if conf.CaptureControlSensor != "" {
		capSensor, err := sensor.FromProvider(deps, conf.CaptureControlSensor)
		if err != nil {
			logger.Warnf("capture control sensor %q not available: %v", conf.CaptureControlSensor, err)
		} else {
			svc.captureSensor = capSensor
			// This sensor resource can outlive a teleop rebuild, leaving grip owners
			// nothing will ever release and capture wedged on. Clear them once here.
			if _, err := capSensor.DoCommand(ctx, map[string]interface{}{"reset-capture": true}); err != nil {
				logger.Warnf("capture reset failed: %v", err)
			}
		}
	}

	// Resolve dependencies and create hands.
	motionSvc, err := motion.FromProvider(deps, "builtin")
	if err != nil {
		logger.Warnf("motion service not available: %v", err)
	}

	for _, hc := range conf.Hands {
		ctrl, err := input.FromProvider(deps, hc.Controller)
		if err != nil {
			survive.Release()
			return nil, fmt.Errorf("controller %q: %w", hc.Controller, err)
		}
		vc, ok := ctrl.(*viveController)
		if !ok {
			survive.Release()
			return nil, fmt.Errorf("controller %q is not a vive controller", hc.Controller)
		}
		// Inject teleop service into the controller's deps so button actions
		// targeting this service can resolve it (avoids circular dep in graph).
		vc.InjectDep(svc.name, svc)

		a, err := arm.FromProvider(deps, hc.Arm)
		if err != nil {
			survive.Release()
			return nil, fmt.Errorf("arm %q: %w", hc.Arm, err)
		}

		var g gripper.Gripper
		if hc.Gripper != "" {
			g, err = gripper.FromProvider(deps, hc.Gripper)
			if err != nil {
				logger.Warnf("gripper %q not available: %v", hc.Gripper, err)
			}
		}

		scale := hc.Scale
		if scale <= 0 {
			scale = 1.0
		}
		rotEnabled := true
		if hc.RotationEnabled != nil {
			rotEnabled = *hc.RotationEnabled
		}
		posDeadzone := hc.PosDeadzoneMM
		if posDeadzone <= 0 {
			posDeadzone = 3.0
		}
		rotDeadzone := hc.RotDeadzoneDeg
		if rotDeadzone <= 0 {
			rotDeadzone = 3.0
		}
		smoothAlpha := hc.SmoothAlpha
		if smoothAlpha <= 0 {
			smoothAlpha = 0.05
		}
		outlierPosMM := hc.OutlierPosMM
		if outlierPosMM <= 0 {
			outlierPosMM = 50.0 // 50mm/frame @ 90Hz ≈ 4.5 m/s
		}
		outlierRotDeg := hc.OutlierRotDeg
		if outlierRotDeg <= 0 {
			outlierRotDeg = 30.0 // 30°/frame @ 90Hz ≈ 2700°/s
		}
		h := &teleopHand{
			name:            hc.Name,
			controller:      vc,
			arm:             a,
			gripper:         g,
			motionSvc:       motionSvc,
			armName:         hc.Arm,
			gripperName:     hc.Gripper,
			scale:           scale,
			rotEnabled:      rotEnabled,
			absoluteRot:     true,
			armFrameMat:     mgl64.Ident4(),
			ctrlToArmOffset: mgl64.Ident4(),
			gripperNotify:   make(chan struct{}, 1),
			posDeadzone:     posDeadzone,
			rotDeadzone:     rotDeadzone,
			smoothAlpha:     smoothAlpha,
			outlierPosMM:    outlierPosMM,
			outlierRotDeg:   outlierRotDeg,
			svc:             svc,
		}
		h.gripperDesired.Store(830)
		if h.gripper != nil {
			go h.gripperLoop(cancelCtx)
		}
		if h.motionSvc != nil {
			go h.teleopStatusLoop(cancelCtx)
		}

		svc.hands = append(svc.hands, h)
	}

	// Start poll loop.
	go svc.pollLoop(cancelCtx, hz)

	return svc, nil
}

func (svc *teleopService) Name() resource.Name {
	return svc.name
}

func (svc *teleopService) Status(ctx context.Context) (map[string]interface{}, error) {
	return map[string]interface{}{}, nil
}

// teleopCommands lists every DoCommand key the teleop service handles.
var teleopCommands = map[string]bool{
	"adjust_calibration": true, "assign": true, "calibrate": true, "force_z_flip": true,
	"get_calibration": true, "get_calibration_quality": true, "get_frame_info": true,
	"get_lighthouse_variance": true, "list_controllers": true, "pair_mode": true,
	"profiling_stats": true, "recalibrate": true, "set_task": true, "toggle_rotation_mode": true,
}

func (svc *teleopService) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	if _, ok := cmd["calibrate"]; ok {
		// Use the first hand's controller for calibration.
		for _, h := range svc.hands {
			cs := h.controller.UpdateState()
			if cs != nil && cs.Connected {
				// Validate that the controller's "up" maps to +Z in robot frame.
				// If not, the Z-flip correction is wrong — toggle it.
				svc.calibMu.RLock()
				lht := svc.lhTransform
				svc.calibMu.RUnlock()
				if !ValidateFrameUp(cs.Mat, lht) {
					svc.logger.Warnf("Controller up-axis inverted in robot frame, toggling Z-flip (was %v)", svc.zFlipApplied)
					svc.setZFlip(!svc.zFlipApplied)
				}
				if yaw, ok := ComputeCalibYaw(cs.Mat); ok {
					svc.saveCalib(yaw)
					yawDeg := yaw * 180 / math.Pi
					svc.logger.Infof("Forward direction calibrated: %.1f° (z_flip=%v)", yawDeg, svc.zFlipApplied)
					return map[string]interface{}{"calibrated": true, "yaw_deg": yawDeg, "z_flip": svc.zFlipApplied}, nil
				}
			}
		}
		return nil, fmt.Errorf("no connected controller available for calibration")
	}

	if _, ok := cmd["get_calibration"]; ok {
		svc.calibMu.RLock()
		calibrated := svc.calibSet
		yaw := svc.calibYaw
		svc.calibMu.RUnlock()
		return map[string]interface{}{
			"calibrated": calibrated,
			"yaw_deg":    yaw * 180 / math.Pi,
			"z_flip":     svc.zFlipApplied,
		}, nil
	}

	if flipCmd, ok := cmd["force_z_flip"]; ok {
		apply, ok := flipCmd.(bool)
		if !ok {
			return nil, fmt.Errorf("force_z_flip: expected boolean value")
		}
		svc.setZFlip(apply)
		return map[string]interface{}{"z_flip_applied": svc.zFlipApplied}, nil
	}

	if _, ok := cmd["get_frame_info"]; ok {
		upZ := survive.FrameUpZ()
		return map[string]interface{}{
			"frame_up_z":     upZ,
			"z_flip_applied": svc.zFlipApplied,
			"frame_checked":  svc.frameChecked.Load(),
		}, nil
	}

	if _, ok := cmd["get_lighthouse_variance"]; ok {
		nLH := survive.LighthouseCount()
		lhVars := make([]float64, nLH)
		maxVar := float64(0)
		for i := 0; i < nLH; i++ {
			v := survive.LighthouseMaxVariance(i)
			lhVars[i] = v
			if v > maxVar {
				maxVar = v
			}
		}
		return map[string]interface{}{
			"lighthouse_variances": lhVars,
			"max_variance":         maxVar,
			"converged":            maxVar > 0 && maxVar < 0.001,
		}, nil
	}

	if _, ok := cmd["get_calibration_quality"]; ok {
		maxVar := float64(0)
		nLH := survive.LighthouseCount()
		lhVars := make([]float64, nLH)
		for i := 0; i < nLH; i++ {
			v := survive.LighthouseMaxVariance(i)
			lhVars[i] = v
			if v > maxVar {
				maxVar = v
			}
		}
		maxDisagreement := float64(-1)
		for _, h := range svc.hands {
			if devName := h.controller.DeviceName(); devName != "" {
				d := survive.LighthouseDisagreement(devName)
				if d > maxDisagreement {
					maxDisagreement = d
				}
			}
		}
		varianceOK := maxVar > 0 && maxVar < 0.001
		disagreementOK := maxDisagreement >= 0 && maxDisagreement < 2.0
		return map[string]interface{}{
			"lighthouse_variances":       lhVars,
			"max_variance":               maxVar,
			"lighthouse_disagreement_mm": maxDisagreement,
			"converged":                  varianceOK && disagreementOK,
			"active_lighthouses":         survive.ActiveLighthouses(),
		}, nil
	}

	if _, ok := cmd["status"]; ok {
		status := make([]map[string]interface{}, len(svc.hands))
		for i, h := range svc.hands {
			h.stateMu.Lock()
			controlling, teleopActive := h.isControlling, h.teleopActive
			h.stateMu.Unlock()
			status[i] = map[string]interface{}{
				"name":          h.name,
				"controlling":   controlling,
				"teleop_active": teleopActive,
			}
		}
		return map[string]interface{}{"hands": status}, nil
	}

	if _, ok := cmd["toggle_rotation_mode"]; ok {
		for _, h := range svc.hands {
			h.absoluteRot = !h.absoluteRot
		}
		mode := "relative"
		if len(svc.hands) > 0 && svc.hands[0].absoluteRot {
			mode = "absolute"
		}
		return map[string]interface{}{"rotation_mode": mode}, nil
	}

	if adjustVal, ok := cmd["adjust_calibration"]; ok {
		degrees, ok := adjustVal.(float64)
		if !ok {
			return nil, fmt.Errorf("adjust_calibration: expected number (degrees)")
		}
		svc.calibMu.RLock()
		currentYaw := svc.calibYaw
		calibrated := svc.calibSet
		svc.calibMu.RUnlock()
		if !calibrated {
			return nil, fmt.Errorf("adjust_calibration: no calibration set yet")
		}
		newYaw := currentYaw + degrees*math.Pi/180.0
		svc.saveCalib(newYaw)
		return map[string]interface{}{
			"adjusted":    true,
			"old_yaw_deg": currentYaw * 180 / math.Pi,
			"new_yaw_deg": newYaw * 180 / math.Pi,
		}, nil
	}

	if _, ok := cmd["list_controllers"]; ok {
		count := survive.ObjectCount()
		var result []map[string]interface{}
		for i := 0; i < count; i++ {
			info := survive.GetObjectInfo(i)
			if !info.IsController {
				continue
			}
			assignedTo := ""
			for _, h := range svc.hands {
				if h.controller.DeviceName() == info.Name {
					assignedTo = h.name
					break
				}
			}
			result = append(result, map[string]interface{}{
				"name":        info.Name,
				"serial":      info.Serial,
				"assigned_to": assignedTo,
			})
		}
		return map[string]interface{}{"controllers": result}, nil
	}

	if assignCmd, ok := cmd["assign"]; ok {
		assignMap, ok := assignCmd.(map[string]interface{})
		if !ok {
			return nil, fmt.Errorf("assign: expected {\"serial\": \"...\", \"hand\": \"...\"}")
		}
		serial, _ := assignMap["serial"].(string)
		handName, _ := assignMap["hand"].(string)
		if serial == "" || handName == "" {
			return nil, fmt.Errorf("assign: serial and hand are required")
		}

		// Find the hand.
		var targetHand *teleopHand
		for _, h := range svc.hands {
			if h.name == handName {
				targetHand = h
				break
			}
		}
		if targetHand == nil {
			return nil, fmt.Errorf("assign: unknown hand %q", handName)
		}

		// Find the device name for this serial.
		count := survive.ObjectCount()
		deviceName := ""
		for i := 0; i < count; i++ {
			info := survive.GetObjectInfo(i)
			if info.Serial == serial {
				deviceName = info.Name
				break
			}
		}
		if deviceName == "" {
			return nil, fmt.Errorf("assign: no controller with serial %q found", serial)
		}

		targetHand.controller.SetDeviceName(deviceName)

		// Update and save the controller map.
		cm := loadControllerMap(svc.calibDir)
		for i, h := range svc.hands {
			if h == targetHand {
				switch i {
				case 0:
					cm.Left = serial
				case 1:
					cm.Right = serial
				}
			}
		}
		saveControllerMap(svc.calibDir, cm, svc.logger)
		svc.logger.Infof("assigned serial %s to hand %q (device=%s)", serial, handName, deviceName)
		return map[string]interface{}{"assigned": true, "device": deviceName}, nil
	}

	if _, ok := cmd["pair_mode"]; ok {
		lsDir, err := bundledLibsurvive()
		if err != nil {
			return nil, fmt.Errorf("pair_mode: %w", err)
		}
		surviveCLI := filepath.Join(lsDir, "bin", "survive-cli")
		if _, err := os.Stat(surviveCLI); err != nil {
			return nil, fmt.Errorf("pair_mode: survive-cli not found at %s (module built before survive-cli was bundled?)", surviveCLI)
		}

		svc.logger.Info("Starting dongle pairing mode...")

		// Lock out the poll loop while libsurvive is released.
		svc.surviveMu.Lock()

		// Release libsurvive so survive-cli can take over USB devices.
		survive.Suspend()

		pairCtx, pairCancel := context.WithTimeout(ctx, 120*time.Second)
		defer pairCancel()

		pairCmd := exec.CommandContext(pairCtx, surviveCLI, "--pair-device")
		pairCmd.Stdout = os.Stdout
		pairCmd.Stderr = os.Stderr
		err = pairCmd.Run()

		// Re-acquire libsurvive.
		if rerr := survive.Resume(pluginLibPath(lsDir)); rerr != nil {
			svc.logger.Errorf("libsurvive restart after pairing failed: %v", rerr)
		}
		svc.surviveMu.Unlock()
		svc.resetDiscovery()

		if err != nil {
			return nil, fmt.Errorf("pair_mode: %w", err)
		}
		svc.logger.Info("Pairing complete")
		return map[string]interface{}{"paired": true}, nil
	}

	if _, ok := cmd["recalibrate"]; ok {
		svc.logger.Info("Recalibrating: clearing libsurvive base station cache and restarting tracking...")

		// Stop any active teleop hands.
		for _, h := range svc.hands {
			// Unconditional: the old h.teleopActive guard missed hands with a nil
			// motionSvc, and leaving isControlling set made the next grip release
			// send a second stop-capture for one grip.
			if c, up := h.claimControl("recalibrate"); up {
				h.stopTeleop(ctx, c)
			}
		}

		// Delete libsurvive cached base station config before restart.
		homeDir, _ := os.UserHomeDir()
		lsConfig := filepath.Join(homeDir, ".config", "libsurvive", "config.json")
		if err := os.Remove(lsConfig); err != nil && !os.IsNotExist(err) {
			svc.logger.Warnf("Failed to remove libsurvive config: %v", err)
		}

		// Clear yaw calibration.
		svc.calibMu.Lock()
		svc.calibYaw = 0
		svc.calibSet = false
		svc.calibMu.Unlock()
		calibPath := filepath.Join(svc.calibDir, "calibration.json")
		if err := os.Remove(calibPath); err != nil && !os.IsNotExist(err) {
			svc.logger.Warnf("Failed to remove calibration file: %v", err)
		}

		// Lock out the poll loop and force-restart libsurvive.
		svc.surviveMu.Lock()

		pluginLib := ""
		if lsDir, err := bundledLibsurvive(); err == nil {
			pluginLib = pluginLibPath(lsDir)
		}
		if err := survive.ForceRestart(pluginLib); err != nil {
			svc.surviveMu.Unlock()
			return nil, fmt.Errorf("recalibrate: %w", err)
		}

		// Reset Z-flip state to base transform.
		svc.setZFlip(false)

		// Wait for libsurvive to re-solve base station positions before returning.
		// We keep surviveMu locked so the poll loop doesn't race us.
		solveDeadline := time.Now().Add(30 * time.Second)
		solved := false
		for time.Now().Before(solveDeadline) {
			if ctx.Err() != nil {
				svc.surviveMu.Unlock()
				return nil, fmt.Errorf("recalibrate: context cancelled while waiting for base station solve")
			}
			survive.PollEvents()
			if upZ := survive.FrameUpZ(); upZ != 0 {
				// Best-guess Z-flip from accelerometer. The forward calibration
				// step will validate and correct this if needed.
				svc.setZFlip(upZ < 0)
				svc.logger.Infof("Frame solve complete (upZ=%.2f, z_flip=%v)", upZ, svc.zFlipApplied)
				svc.frameChecked.Store(true)
				solved = true
				break
			}
			time.Sleep(50 * time.Millisecond)
		}

		// Fallback: if OOTX accel data never arrived, try controller-based z-flip detection.
		if !solved {
			svc.logger.Info("OOTX accel unavailable, waiting for controller tracking to detect z-flip...")
			ctrlDeadline := time.Now().Add(30 * time.Second)
			for time.Now().Before(ctrlDeadline) {
				if ctx.Err() != nil {
					svc.surviveMu.Unlock()
					return nil, fmt.Errorf("recalibrate: context cancelled while waiting for controller tracking")
				}
				survive.PollEvents()
				// Check all known objects for a controller with valid pose.
				nObj := survive.ObjectCount()
				for i := 0; i < nObj; i++ {
					info := survive.GetObjectInfo(i)
					if !info.IsController {
						continue
					}
					data := survive.GetController(info.Name)
					if data.PoseValid {
						mat := Mat34ToMat4(data.Mat)
						svc.calibMu.RLock()
						lht := svc.lhTransform
						svc.calibMu.RUnlock()
						if !ValidateFrameUp(mat, lht) {
							svc.logger.Warn("Controller frame check: Z inverted after recalibrate, applying flip")
							svc.setZFlip(true)
						} else {
							svc.logger.Info("Controller frame check: orientation OK after recalibrate")
						}
						svc.frameChecked.Store(true)
						solved = true
						break
					}
				}
				if solved {
					break
				}
				time.Sleep(100 * time.Millisecond)
			}
		}

		// Release the lock so the poll loop resumes — it feeds the solver
		// new measurement data as the user waves controllers around.
		svc.surviveMu.Unlock()
		svc.resetDiscovery()

		if !solved {
			svc.frameChecked.Store(false)
			svc.logger.Warn("Base stations did not solve within 60s — tracking may be unavailable")
			return map[string]interface{}{"recalibrated": true, "base_stations_solved": false}, nil
		}

		// Phase 2: wait for convergence by monitoring inter-lighthouse agreement.
		// The poll loop is running and feeding the solver. We passively check:
		//   1. Lighthouse disagreement: do the two base stations agree on controller position?
		//   2. Variance: has each individual lighthouse solve converged?
		const (
			varianceThreshold     = 0.001 // max acceptable variance per lighthouse
			disagreementThreshold = 2.0   // max acceptable inter-LH disagreement (mm)
			convergenceTimeout    = 60 * time.Second
		)

		svc.logger.Info("Base stations detected — slowly wave controllers around the tracking area for best calibration quality...")

		// Haptic buzz on all controllers to signal "move me".
		if svc.surviveMu.TryLock() {
			nObj := survive.ObjectCount()
			for i := 0; i < nObj; i++ {
				info := survive.GetObjectInfo(i)
				if info.IsController {
					survive.Haptic(info.Name, 0.5, 200)
				}
			}
			svc.surviveMu.Unlock()
		}

		converged := false
		convergenceDeadline := time.Now().Add(convergenceTimeout)
		lastLog := time.Time{}
		var finalDisagreement, finalMaxVar float64

		for time.Now().Before(convergenceDeadline) {
			if ctx.Err() != nil {
				break
			}

			// Check every 500ms.
			if time.Since(lastLog) < 500*time.Millisecond {
				time.Sleep(50 * time.Millisecond)
				continue
			}
			lastLog = time.Now()

			// Read variance (read-only access to C struct, safe without lock).
			maxVar := float64(0)
			nLH := survive.LighthouseCount()
			for i := 0; i < nLH; i++ {
				v := survive.LighthouseMaxVariance(i)
				if v > maxVar {
					maxVar = v
				}
			}

			// Read per-lighthouse disagreement for each controller.
			maxDisagreement := float64(-1)
			for _, h := range svc.hands {
				if devName := h.controller.DeviceName(); devName != "" {
					d := survive.LighthouseDisagreement(devName)
					if d > maxDisagreement {
						maxDisagreement = d
					}
				}
			}

			finalDisagreement = maxDisagreement
			finalMaxVar = maxVar

			activeLH := survive.ActiveLighthouses()

			if maxVar <= 0 {
				svc.logger.Infof("Calibrating: waiting for solve data... (active lighthouses: %d)", activeLH)
				continue
			}

			if maxDisagreement >= 0 {
				svc.logger.Infof("Calibrating: LH disagreement=%.1fmm, variance=%.6f (target: <%.0fmm, <%.4f)",
					maxDisagreement, maxVar, disagreementThreshold, varianceThreshold)
			} else {
				svc.logger.Infof("Calibrating: variance=%.6f, LH disagreement unavailable — ensure both base stations see a controller (target: <%.4f)",
					maxVar, varianceThreshold)
			}

			varianceOK := maxVar < varianceThreshold
			disagreementOK := maxDisagreement >= 0 && maxDisagreement < disagreementThreshold
			if varianceOK && disagreementOK {
				converged = true
				svc.logger.Infof("Base station calibration converged — disagreement=%.1fmm, variance=%.6f", maxDisagreement, maxVar)
				break
			}
		}

		if !converged {
			svc.logger.Warnf("Convergence timeout: disagreement=%.1fmm, variance=%.6f. Try waving controllers where both base stations can see them.",
				finalDisagreement, finalMaxVar)
		}

		result := map[string]interface{}{
			"recalibrated":               true,
			"base_stations_solved":       true,
			"converged":                  converged,
			"max_variance":               finalMaxVar,
			"lighthouse_disagreement_mm": finalDisagreement,
			"active_lighthouses":         survive.ActiveLighthouses(),
		}
		if converged {
			svc.logger.Info("Recalibration complete. Use 'calibrate' or trackpad-up to set forward direction.")
		} else {
			svc.logger.Info("Recalibration complete (not fully converged). Use 'calibrate' or trackpad-up to set forward direction.")
		}
		return result, nil
	}

	if taskCmd, ok := cmd["set_task"]; ok {
		if svc.captureSensor != nil {
			return svc.captureSensor.DoCommand(ctx, map[string]interface{}{"set_task": taskCmd})
		}
		return nil, fmt.Errorf("no capture control sensor configured")
	}

	if _, ok := cmd["profiling_stats"]; ok {
		result := map[string]interface{}{}
		for _, h := range svc.hands {
			result[h.name] = map[string]interface{}{
				"frame_seq":                  h.frameSeq.Load(),
				"drop_count_total":           h.dropCount.Load(),
				"drop_rate_ewma_pct":         atomicLoadFloat64(&h.ewmaDropRate) * 100,
				"deadzone_filtered_ewma_pct": atomicLoadFloat64(&h.ewmaDzRate) * 100,
				"last_grpc_ms":               float64(h.lastGrpcNanos.Load()) / 1e6,
				"consecutive_drops":          h.consecutiveDrops.Load(),
			}
		}
		return result, nil
	}

	return nil, fmt.Errorf("unknown command: %v", cmd)
}

func (svc *teleopService) Close(ctx context.Context) error {
	svc.cancelFunc()
	// Use a short timeout so remote DoCommand calls in stopTeleop don't block
	// server shutdown when the resources are already disconnected.
	closeCtx, cancel := context.WithTimeout(ctx, 2*time.Second)
	defer cancel()
	for _, h := range svc.hands {
		if c, up := h.claimControl("shutdown"); up {
			h.stopTeleop(closeCtx, c)
		}
	}
	select {
	case <-svc.pollDone:
	case <-closeCtx.Done():
		svc.logger.Warn("poll loop did not stop before close; skipping libsurvive release")
		return nil
	}
	survive.Release()
	return nil
}

// resetDiscovery forces controller re-discovery after libsurvive was re-initialized.
func (svc *teleopService) resetDiscovery() {
	svc.controllersAssigned = false
	svc.firstControllerSeen = time.Time{}
	svc.serialWaitLogged = false
}

// ---------------------------------------------------------------------------
// Frame orientation
// ---------------------------------------------------------------------------

// setZFlip idempotently sets or clears the Rx(180°) Z-flip correction on
// svc.lhTransform. Tracking the state explicitly prevents double-application.
func (svc *teleopService) setZFlip(apply bool) {
	if apply == svc.zFlipApplied {
		return
	}
	svc.calibMu.Lock()
	svc.lhTransform = BaseLighthouseTransform
	if apply {
		svc.lhTransform = mgl64.HomogRotate3DX(math.Pi).Mul4(svc.lhTransform)
	}
	svc.calibMu.Unlock()
	svc.zFlipApplied = apply
	svc.logger.Infof("Z-flip correction set to %v", apply)
}

// ---------------------------------------------------------------------------
// Calibration
// ---------------------------------------------------------------------------

func ComputeCalibYaw(m mgl64.Mat4) (float64, bool) {
	cfx := m.At(0, 1)
	cfy := m.At(1, 1)
	mag := math.Sqrt(cfx*cfx + cfy*cfy)
	if mag < 1e-6 {
		return 0, false
	}
	return math.Atan2(-cfx/mag, cfy/mag), true
}

type calibData struct {
	Yaw   float64 `json:"yaw"`
	ZFlip bool    `json:"z_flip,omitempty"`
}

func (svc *teleopService) loadCalib() {
	path := filepath.Join(svc.calibDir, "calibration.json")
	b, err := os.ReadFile(path)
	if err != nil {
		svc.logger.Info("No calibration file, forward = raw tracking frame")
		return
	}
	var cd calibData
	if err := json.Unmarshal(b, &cd); err != nil {
		svc.logger.Warnf("Bad calibration file: %v", err)
		return
	}
	svc.calibMu.Lock()
	svc.calibYaw = cd.Yaw
	svc.calibSet = true
	svc.calibMu.Unlock()
	svc.setZFlip(cd.ZFlip)
	svc.logger.Infof("Calibration loaded: yaw=%.1f° z_flip=%v", cd.Yaw*180/math.Pi, cd.ZFlip)
}

func (svc *teleopService) saveCalib(yaw float64) {
	svc.calibMu.Lock()
	svc.calibYaw = yaw
	svc.calibSet = true
	svc.calibMu.Unlock()
	path := filepath.Join(svc.calibDir, "calibration.json")
	b, _ := json.Marshal(calibData{Yaw: yaw, ZFlip: svc.zFlipApplied})
	if err := os.WriteFile(path, b, 0644); err != nil {
		svc.logger.Warnf("Failed to save calibration: %v", err)
	} else {
		svc.logger.Infof("Calibrated forward: yaw=%.1f° z_flip=%v (saved)", yaw*180/math.Pi, svc.zFlipApplied)
	}
}

// ---------------------------------------------------------------------------
// Controller discovery
// ---------------------------------------------------------------------------

type controllerMapData struct {
	Left  string `json:"left"`
	Right string `json:"right"`
}

func loadControllerMap(dir string) controllerMapData {
	var m controllerMapData
	b, err := os.ReadFile(filepath.Join(dir, "controller_map.json"))
	if err != nil {
		return m
	}
	if err := json.Unmarshal(b, &m); err != nil {
		return controllerMapData{}
	}
	return m
}

func saveControllerMap(dir string, m controllerMapData, logger logging.Logger) {
	b, _ := json.MarshalIndent(m, "", "  ")
	if err := os.WriteFile(filepath.Join(dir, "controller_map.json"), b, 0644); err != nil {
		logger.Warnf("failed to save controller map: %v", err)
	}
}

// discoverAndAssignControllers finds libsurvive objects and assigns them to
// the viveController instances based on serial numbers from controller_map.json.
func (svc *teleopService) discoverAndAssignControllers() {
	count := survive.ObjectCount()
	if count == 0 {
		return
	}
	type discovered struct {
		name   string
		serial string
	}
	var controllers []discovered
	for i := 0; i < count; i++ {
		info := survive.GetObjectInfo(i)
		if info.IsController {
			controllers = append(controllers, discovered{name: info.Name, serial: info.Serial})
		}
	}
	if len(controllers) == 0 {
		if !svc.controllersAssigned {
			svc.logger.Debugf("found %d tracked objects but 0 controllers", count)
		}
		return
	}

	if !svc.controllersAssigned {
		// Wait for serials if not all available yet (up to 15s after first discovery).
		if svc.firstControllerSeen.IsZero() {
			svc.firstControllerSeen = time.Now()
			svc.logger.Infof("found %d controllers, checking serial numbers...", len(controllers))
		}
		allSerialsAvailable := true
		for _, c := range controllers {
			if c.serial == "" {
				allSerialsAvailable = false
				break
			}
		}
		if !allSerialsAvailable && time.Since(svc.firstControllerSeen) < 15*time.Second {
			if !svc.serialWaitLogged {
				svc.logger.Info("Waiting for controller serial numbers (up to 15s)...")
				svc.serialWaitLogged = true
			}
			return
		}

		for _, c := range controllers {
			svc.logger.Infof("discovered controller %s serial=%s", c.name, c.serial)
		}
	}

	// Build serial→name lookup.
	serialToName := map[string]string{}
	nameExists := map[string]bool{}
	for _, c := range controllers {
		if c.serial != "" {
			serialToName[c.serial] = c.name
		}
		nameExists[c.name] = true
	}

	// Validate existing assignments — clear any that point to objects
	// no longer present in libsurvive (e.g. after restart or USB reconnect).
	for _, h := range svc.hands {
		dn := h.controller.DeviceName()
		if dn != "" && !nameExists[dn] {
			svc.logger.Warnf("[%s] device %q no longer exists, clearing assignment", h.name, dn)
			h.controller.SetDeviceName("")
		}
	}

	// Load saved serial mapping.
	cm := loadControllerMap(svc.calibDir)

	// For each hand, try to match its controller by serial.
	// Hands are ordered; first hand gets first controller if no serial match.
	assigned := map[string]bool{}
	for _, h := range svc.hands {
		serial := h.controller.SerialNumber()
		if serial != "" {
			if name, ok := serialToName[serial]; ok {
				h.controller.SetDeviceName(name)
				assigned[name] = true
				continue
			}
		}
	}

	// Try saved map: first hand = "left", second hand = "right" by convention.
	for i, h := range svc.hands {
		if h.controller.DeviceName() != "" {
			continue
		}
		var savedSerial string
		switch i {
		case 0:
			savedSerial = cm.Left
		case 1:
			savedSerial = cm.Right
		}
		if savedSerial != "" {
			if name, ok := serialToName[savedSerial]; ok && !assigned[name] {
				h.controller.SetDeviceName(name)
				assigned[name] = true
				continue
			}
		}
	}

	// Assign remaining controllers to unassigned hands in order.
	for _, h := range svc.hands {
		if h.controller.DeviceName() != "" {
			continue
		}
		for _, c := range controllers {
			if !assigned[c.name] {
				h.controller.SetDeviceName(c.name)
				assigned[c.name] = true
				break
			}
		}
	}

	// Update and save the controller map.
	needSave := false
	for i, h := range svc.hands {
		devName := h.controller.DeviceName()
		if devName == "" {
			continue
		}
		for _, c := range controllers {
			if c.name == devName && c.serial != "" {
				if i == 0 && cm.Left != c.serial {
					cm.Left = c.serial
					needSave = true
				} else if i == 1 && cm.Right != c.serial {
					cm.Right = c.serial
					needSave = true
				}
			}
		}
	}
	if needSave {
		saveControllerMap(svc.calibDir, cm, svc.logger)
		svc.logger.Infof("controller map saved: left=%s right=%s", cm.Left, cm.Right)
	} else if !svc.controllersAssigned && (cm.Left != "" || cm.Right != "") {
		svc.logger.Infof("controller map matched: left=%s right=%s", cm.Left, cm.Right)
	}

	if !svc.controllersAssigned {
		for _, h := range svc.hands {
			svc.logger.Infof("hand %q → device %q", h.name, h.controller.DeviceName())
		}
		svc.controllersAssigned = true
	}
}

// ---------------------------------------------------------------------------
// Poll loop
// ---------------------------------------------------------------------------

func (svc *teleopService) pollLoop(ctx context.Context, hz int) {
	defer close(svc.pollDone)
	interval := time.Duration(float64(time.Second) / float64(hz))
	svc.logger.Infof("Polling at %d Hz (%.1f ms)", hz, float64(interval)/float64(time.Millisecond))

	lastScan := time.Time{}

	for {
		start := time.Now()

		// Skip this iteration if libsurvive is being restarted (recalibrate/pair).
		if !svc.surviveMu.TryLock() {
			select {
			case <-ctx.Done():
				return
			case <-time.After(interval):
			}
			continue
		}

		// Periodic device scan (every 2s).
		if time.Since(lastScan) > 2*time.Second {
			// Check frame orientation once after libsurvive solves base station positions.
			if !svc.frameChecked.Load() {
				upZ := survive.FrameUpZ()
				if upZ != 0 {
					// OOTX accelerometer data available — use it.
					svc.setZFlip(upZ < 0)
					svc.frameChecked.Store(true)
					svc.logger.Infof("Frame solve complete (upZ=%.2f, z_flip=%v)", upZ, svc.zFlipApplied)
				} else if svc.controllersAssigned {
					// Fallback: OOTX unavailable, use controller tracking matrix.
					for _, h := range svc.hands {
						cs := h.controller.UpdateState()
						if cs != nil && cs.Connected {
							svc.calibMu.RLock()
							lht := svc.lhTransform
							svc.calibMu.RUnlock()
							if !ValidateFrameUp(cs.Mat, lht) {
								svc.logger.Warnf("Controller frame check: Z inverted, toggling flip (was %v)", svc.zFlipApplied)
								svc.setZFlip(!svc.zFlipApplied)
							} else {
								svc.logger.Infof("Controller frame check: orientation OK (z_flip=%v)", svc.zFlipApplied)
							}
							svc.frameChecked.Store(true)
							break
						}
					}
				}
			}
			svc.discoverAndAssignControllers()
			lastScan = time.Now()
			// Periodic flush of session log buffers.
			for _, h := range svc.hands {
				h.flushLog()
			}
		}

		survive.PollEvents()

		// Check libsurvive health (transition detection only — no per-frame cost).
		if running := survive.IsRunning(); !running && svc.lastLibsurviveRunning {
			svc.logger.Errorf("libsurvive stopped running -- all controllers unavailable")
			svc.lastLibsurviveRunning = false
		} else if running && !svc.lastLibsurviveRunning {
			svc.logger.Infof("libsurvive is running again")
			svc.lastLibsurviveRunning = true
			svc.restartAttempts = 0
		}

		// Auto-restart libsurvive if it stopped (rate-limited, max 3 attempts).
		if !svc.lastLibsurviveRunning && time.Since(svc.lastRestartAttempt) > 5*time.Second && svc.restartAttempts < 3 {
			svc.restartAttempts++
			svc.logger.Warnf("attempting libsurvive restart (%d/3)", svc.restartAttempts)
			svc.lastRestartAttempt = time.Now()
			if err := survive.ForceRestart(svc.pluginPath); err != nil {
				svc.logger.Errorf("libsurvive restart failed: %v", err)
			} else {
				svc.logger.Infof("libsurvive restarted successfully")
				svc.lastLibsurviveRunning = true
				svc.resetDiscovery()
				svc.frameChecked.Store(false)
				svc.restartAttempts = 0
			}
		}

		for _, h := range svc.hands {
			cs := h.controller.UpdateState()
			if cs == nil {
				if !h.lastStateWasNil {
					h.lastStateWasNil = true
					h.staleCycles++
					devName := h.controller.DeviceName()
					svc.logger.Warnf("[%s] controller %q stopped returning data (libsurvive running=%v)",
						h.name, devName, survive.IsRunning())
					// Clean up teleop state if we were actively controlling.
					if c, up := h.claimControl("controller lost"); up {
						svc.logger.Warnf("[%s] controller lost while controlling -- stopping teleop", h.name)
						go h.stopTeleop(ctx, c)
					}
					// Clear stale device name and force re-discovery.
					h.controller.SetDeviceName("")
					svc.controllersAssigned = false
					lastScan = time.Time{}
				}
				continue
			}
			if h.lastStateWasNil {
				h.lastStateWasNil = false
				// TODO: remove verbose logging after confirming reconnect fix works
				svc.logger.Infof("[%s] controller %q resumed (connected=%v)", h.name, h.controller.DeviceName(), cs.Connected)
				// Snapshot current button state to prevent false edges on return.
				h.wasGrip = cs.Grip
				h.wasTrackpad = cs.TrackpadPressed
			}
			if !h.firstDataLog {
				h.firstDataLog = true
				svc.logger.Infof("[%s] receiving tracking data (device=%s, connected=%v)", h.name, h.controller.DeviceName(), cs.Connected)
			}
			h.tick(ctx, *cs)
		}
		svc.surviveMu.Unlock()

		elapsed := time.Since(start)
		if sleep := interval - elapsed; sleep > 0 {
			select {
			case <-ctx.Done():
				return
			case <-time.After(sleep):
			}
		} else {
			select {
			case <-ctx.Done():
				return
			default:
			}
		}
	}
}

// ---------------------------------------------------------------------------
// Hand logic
// ---------------------------------------------------------------------------

func (h *teleopHand) teleopComponentName() string {
	if h.gripperName != "" {
		return h.gripperName
	}
	return h.armName
}

func (h *teleopHand) sendHaptic(intensity, durationMs float64) {
	devName := h.controller.DeviceName()
	if devName != "" {
		survive.Haptic(devName, intensity, durationMs)
	}
}

func (h *teleopHand) teleopStatusLoop(ctx context.Context) {
	ticker := time.NewTicker(200 * time.Millisecond)
	defer ticker.Stop()
	for {
		select {
		case <-ctx.Done():
			return
		case <-ticker.C:
		}
		h.stateMu.Lock()
		active := h.teleopActive
		h.stateMu.Unlock()
		if !active {
			continue
		}
		resp, err := h.motionSvc.DoCommand(ctx, map[string]interface{}{
			"teleop_status": true,
		})
		if err != nil {
			h.svc.logger.Warnf("[%s] teleop_status: %v", h.name, err)
			continue
		}
		if statusVal, ok := resp["teleop_status"]; ok {
			if statusMap, ok := statusVal.(map[string]interface{}); ok {
				if errVal, ok := statusMap["error"]; ok && errVal != nil {
					if errStr, ok := errVal.(string); ok && errStr != "" {
						h.svc.logger.Warnf("[%s] teleop error: %s", h.name, errStr)
						h.sendHaptic(0.3, 100)
					}
				}
				// Log RDK-side timing into session JSONL.
				h.writeLog(fmt.Sprintf(
					`{"t":%d,"event":"rdk_status","inputs_ms":%.3f,"plan_ms":%.3f,"exec_ms":%.3f,"exec_wait_ms":%.3f,"plan_count":%v,"exec_count":%v,"queued_poses":%v,"queued_plans":%v}`+"\n",
					time.Now().UnixMilli(),
					toFloat64(statusMap["last_inputs_ms"]),
					toFloat64(statusMap["last_plan_ms"]),
					toFloat64(statusMap["last_exec_ms"]),
					toFloat64(statusMap["last_exec_wait_ms"]),
					statusMap["plan_count"],
					statusMap["exec_count"],
					statusMap["queued_poses"],
					statusMap["queued_plans"],
				))
			}
		}
	}
}

func (h *teleopHand) gripperLoop(ctx context.Context) {
	lastSent := int64(-1)
	for {
		select {
		case <-ctx.Done():
			return
		case <-h.gripperNotify:
		}
		pos := h.gripperDesired.Load()
		if pos == lastSent {
			continue
		}
		lastSent = pos
		cmd := map[string]interface{}{"set": int(pos)}
		if _, err := h.gripper.DoCommand(ctx, cmd); err != nil {
			h.svc.logger.Warnf("[%s] gripper set %d: %v", h.name, int(pos), err)
		}
	}
}

func (h *teleopHand) tick(ctx context.Context, cs ControllerState) {
	// Gripper: trigger → proportional position.
	if h.gripper != nil {
		pos := 830 - int(cs.Trigger*820)
		if pos < 10 {
			pos = 10
		}
		// Warn on large single-tick jumps — usually a trigger spike past the filter.
		jump := pos - h.lastGripperPos
		if jump < 0 {
			jump = -jump
		}
		if h.gripperPosInit && jump > 400 {
			h.svc.logger.Warnf("[%s] large gripper jump: %d->%d (trigger=%.3f)", h.name, h.lastGripperPos, pos, cs.Trigger)
		}
		h.lastGripperPos = pos
		h.gripperPosInit = true
		h.gripperDesired.Store(int64(pos))
		select {
		case h.gripperNotify <- struct{}{}:
		default:
		}
	}

	if !cs.Connected {
		return
	}

	// Trackpad up: internal calibrate (only if controller has no trackpad_up_action configured).
	if cs.TrackpadPressed && !h.wasTrackpad && !h.controller.HasTrackpadUpAction() {
		x := cs.Trackpad[0]
		y := cs.Trackpad[1]
		if math.Abs(y) >= math.Abs(x) && y < -0.3 {
			h.svc.calibMu.RLock()
			lht := h.svc.lhTransform
			h.svc.calibMu.RUnlock()
			if !ValidateFrameUp(cs.Mat, lht) {
				h.svc.logger.Warnf("[%s] Controller up-axis inverted, toggling Z-flip (was %v)", h.name, h.svc.zFlipApplied)
				h.svc.setZFlip(!h.svc.zFlipApplied)
			}
			if yaw, ok := ComputeCalibYaw(cs.Mat); ok {
				h.svc.saveCalib(yaw)
				h.sendHaptic(0.3, 80)
			}
		}
	}
	h.wasTrackpad = cs.TrackpadPressed

	// Grip: start/stop arm control.
	if cs.Grip && !h.wasGrip {
		if h.startPending.CompareAndSwap(false, true) {
			// Bump and capture the epoch in one hold, on this thread. Reading it at
			// goroutine entry instead would let a release land in the spawn gap and
			// become the goroutine's own baseline, so the staleness check below would
			// see no change and commit control for an already-released grip.
			h.stateMu.Lock()
			h.gripEpoch++
			epoch := h.gripEpoch
			h.stateMu.Unlock()
			h.startControl(ctx, cs, epoch)
		} else {
			// A previous start is still dialing. This grip edge is consumed and
			// wasGrip is about to go true, so the press is inert until the operator
			// releases and presses again — a distinct single pulse tells them to.
			h.svc.logger.Debugf("[%s] grip press dropped: start already in flight", h.name)
			h.sendHaptic(0.9, 60)
		}
	} else if !cs.Grip && h.wasGrip {
		// No isControlling guard: a release must tear down whatever is up, including
		// a hand that captured but never reached isControlling.
		if c, up := h.claimControl("grip released"); up {
			h.sendHaptic(0.3, 80)
			go h.stopTeleop(ctx, c)
		}
	}
	h.wasGrip = cs.Grip

	h.stateMu.Lock()
	controlling := h.isControlling
	h.stateMu.Unlock()
	if controlling {
		h.controlFrame(ctx, cs)
	}
}

func (h *teleopHand) startControl(ctx context.Context, cs ControllerState, epoch uint64) {
	// Spawn unconditionally. startPending was claimed at the press site but is
	// released by the defer below, so any early return added ahead of this go
	// statement would wedge startPending true and disable this hand's grips for
	// good.
	go func() {
		defer h.startPending.Store(false)
		componentName := h.gripperName
		if componentName == "" {
			componentName = h.armName
		}
		var currentPose spatialmath.Pose
		if h.motionSvc != nil {
			pif, err := h.motionSvc.GetPose(ctx, componentName, "world", nil, nil)
			if err != nil {
				h.svc.logger.Warnf("[%s] startControl: GetPose: %v (falling back to arm.EndPosition)", h.name, err)
				ep, err2 := h.arm.EndPosition(ctx, nil)
				if err2 != nil {
					h.svc.logger.Warnf("[%s] startControl: EndPosition: %v", h.name, err2)
					return
				}
				currentPose = ep
			} else {
				currentPose = pif.Pose()
			}
		} else {
			ep, err := h.arm.EndPosition(ctx, nil)
			if err != nil {
				h.svc.logger.Warnf("[%s] startControl: EndPosition: %v", h.name, err)
				return
			}
			currentPose = ep
		}

		pt := currentPose.Point()
		ori := currentPose.Orientation()
		ovd := ori.OrientationVectorDegrees()

		h.robotRefPos = [3]float64{pt.X, pt.Y, pt.Z}

		ovRad := spatialmath.NewOrientationVector()
		ovRad.OX = ovd.OX
		ovRad.OY = ovd.OY
		ovRad.OZ = ovd.OZ
		ovRad.Theta = ovd.Theta * math.Pi / 180
		rq := ovRad.Quaternion()
		h.robotRefMat = mgl64.Quat{W: rq.Real, V: mgl64.Vec3{rq.Imag, rq.Jmag, rq.Kmag}}.Normalize().Mat4()

		h.ctrlRefPos = cs.Pos

		h.svc.calibMu.RLock()
		yaw := h.svc.calibYaw
		lht := h.svc.lhTransform
		h.svc.calibMu.RUnlock()
		h.calibTransform = lht
		if yaw != 0 {
			yawM := mgl64.HomogRotate3DZ(yaw)
			h.calibTransform = lht.Mul4(yawM)
		}

		calibInv := h.calibTransform.Inv()
		h.ctrlRefRotRobot = h.calibTransform.Mul4(cs.Mat).Mul4(calibInv)
		h.ctrlToArmOffset = h.ctrlRefRotRobot.Inv().Mul4(h.robotRefMat)

		if h.motionSvc != nil {
			compName := h.teleopComponentName()
			startReq := fmt.Sprintf(
				`{"name":"builtin","component_name":"%s","destination":{"reference_frame":"world","pose":{"x":%f,"y":%f,"z":%f,"o_x":%f,"o_y":%f,"o_z":%f,"theta":%f}}}`,
				compName, pt.X, pt.Y, pt.Z, ovd.OX, ovd.OY, ovd.OZ, ovd.Theta,
			)
			if _, err := h.motionSvc.DoCommand(ctx, map[string]interface{}{
				"teleop_start": startReq,
			}); err != nil {
				h.svc.logger.Warnf("[%s] teleop_start failed: %v", h.name, err)
				h.sendHaptic(0.8, 200)
				return
			}
			h.stateMu.Lock()
			h.teleopActive = true
			h.stateMu.Unlock()
			h.svc.logger.Infof("[%s] teleop_start sent for %s", h.name, compName)

			logName := fmt.Sprintf("teleop_%s_%s.jsonl", h.name, time.Now().Format("20060102_150405"))
			if f, err := os.Create(logName); err != nil {
				h.svc.logger.Warnf("[%s] failed to create log file %s: %v", h.name, logName, err)
			} else {
				h.logFile = f
				h.logWriter = bufio.NewWriter(f)
			}
		}

		if h.svc.captureSensor != nil {
			if _, err := h.svc.captureSensor.DoCommand(ctx, map[string]interface{}{
				"start-capture": h.name,
				"grip":          epoch,
			}); err != nil {
				h.svc.logger.Warnf("[%s] capture start failed: %v", h.name, err)
			} else {
				// Commit immediately, before the epoch check below, so the flag always
				// reflects the message actually sent — otherwise an abort would leave
				// this owner in the sensor's set with nothing to release it.
				h.stateMu.Lock()
				h.captureActive = true
				h.stateMu.Unlock()
			}
		}

		h.errorTimeout = time.Time{}
		h.lastSentPose = nil
		h.smoothState = nil
		h.outlierStreak = 0

		h.stateMu.Lock()
		stale := h.gripEpoch != epoch
		if !stale {
			h.isControlling = true
		}
		h.stateMu.Unlock()

		if stale {
			// Released while we were dialing. Tear down what we started rather than
			// commit control for a grip nobody holds; the claim picks up captureActive
			// and teleopActive from steps above, so the matching stops do get sent.
			h.svc.logger.Infof("[%s] grip released during start, aborting", h.name)
			if c, up := h.claimControl("start aborted"); up {
				// The release already bumped the epoch, so claimControl reports the new
				// generation. Override it with the one our start-capture was sent under,
				// or the sensor would reject this stop as stale and leak the owner.
				c.gripID = epoch
				h.stopTeleop(ctx, c)
			}
			return
		}

		h.sendHaptic(0.5, 100)
		h.svc.logger.Infof("[%s] control started at (%.1f, %.1f, %.1f)", h.name, pt.X, pt.Y, pt.Z)
	}()
}

func (h *teleopHand) controlFrame(ctx context.Context, cs ControllerState) {
	h.frameSeq.Add(1)
	now := time.Now()
	if now.Sub(h.lastCmdTime) < cmdInterval {
		return
	}
	if !h.errorTimeout.IsZero() && now.Before(h.errorTimeout) {
		return
	}

	dx := cs.Pos[0] - h.ctrlRefPos[0]
	dy := cs.Pos[1] - h.ctrlRefPos[1]
	dz := cs.Pos[2] - h.ctrlRefPos[2]
	delta := h.calibTransform.Mul4x1(mgl64.Vec4{dx, dy, dz, 0})
	scaleMM := h.scale * 1000
	tx := h.robotRefPos[0] + delta[0]*scaleMM
	ty := h.robotRefPos[1] + delta[1]*scaleMM
	tz := h.robotRefPos[2] + delta[2]*scaleMM

	// Compute target rotation as a quaternion (avoids OV singularity during smoothing).
	var targetQuat mgl64.Quat
	if h.rotEnabled {
		if h.absoluteRot {
			absRotRobot := h.calibTransform.Mul4(cs.Mat)
			gripCorrection := mgl64.HomogRotate3DX(math.Pi / 2).Mul4(mgl64.HomogRotate3DZ(70.0 * math.Pi / 180.0))
			corrected := absRotRobot.Mul4(gripCorrection)
			targetQuat = mgl64.Mat4ToQuat(corrected).Normalize()
		} else {
			calibInv := h.calibTransform.Inv()
			curRotRobot := h.calibTransform.Mul4(cs.Mat).Mul4(calibInv)
			targetRot := curRotRobot.Mul4(h.ctrlToArmOffset)
			targetQuat = mgl64.Mat4ToQuat(targetRot).Normalize()
		}
	} else {
		targetQuat = mgl64.Mat4ToQuat(h.robotRefMat).Normalize()
	}

	rawPos := [3]float64{tx, ty, tz}

	if math.IsNaN(tx) || math.IsNaN(targetQuat.W) {
		return
	}

	// Outlier rejection: skip physically impossible jumps.
	// Three layers: (1) raw-to-raw comparison prevents smoothing-lag false positives,
	// (2) raw update on rejection prevents single-glitch cascades,
	// (3) streak counter resets smooth state after sustained rejection (escape valve).
	if IsOutlier(h.smoothState, rawPos, targetQuat, h.outlierPosMM, h.outlierRotDeg) {
		h.outlierStreak++
		h.smoothState.RawPos = rawPos
		h.smoothState.RawQuat = targetQuat
		if h.outlierStreak >= 5 {
			// Tracking jumped permanently — accept new position and reset smooth state.
			h.smoothState = &SmoothState{
				Pos: rawPos, Quat: targetQuat.Normalize(),
				RawPos: rawPos, RawQuat: targetQuat.Normalize(),
			}
			h.outlierStreak = 0
			h.svc.logger.Infof("[%s] outlier streak reset: accepting new tracking position", h.name)
			// Fall through to SmoothPose below.
		} else {
			h.writeLog(fmt.Sprintf(
				`{"t":%d,"event":"outlier_rejected","seq":%d,"streak":%d}`+"\n",
				now.UnixMilli(), h.frameSeq.Load(), h.outlierStreak,
			))
			return
		}
	}
	h.outlierStreak = 0

	// SLERP-smooth rotation, EMA-smooth position. OV conversion happens inside.
	candidate, newState := SmoothPose(h.smoothState, rawPos, targetQuat, h.smoothAlpha)
	h.smoothState = newState

	// Also compute raw OV for logging (pre-smoothing).
	// rawOZ == nzz (Z-component of the OV direction vector, singularity indicator).
	rawOX, rawOY, rawOZ, rawTheta := QuatToOVDeg(targetQuat)
	nzz := rawOZ

	if !ExceedsDeadzone(h.lastSentPose, candidate, h.posDeadzone, h.rotDeadzone) {
		h.deadzoneFiltered++
		// Update EWMA for deadzone rate (alpha=0.05 ~ last ~20 samples weighted)
		atomicStoreFloat64(&h.ewmaDzRate, 0.05*1.0+0.95*atomicLoadFloat64(&h.ewmaDzRate))
		return
	}
	// Deadzone passed — update EWMA with 0
	atomicStoreFloat64(&h.ewmaDzRate, 0.95*atomicLoadFloat64(&h.ewmaDzRate))
	dzSince := h.deadzoneFiltered
	if h.deadzoneFiltered > 0 {
		h.svc.logger.Debugf("[%s] deadzone: suppressed %d frames", h.name, h.deadzoneFiltered)
		h.deadzoneFiltered = 0
	}

	h.lastCmdTime = now

	h.stateMu.Lock()
	teleopUp := h.teleopActive
	h.stateMu.Unlock()
	if h.motionSvc != nil && teleopUp {
		moveReq := fmt.Sprintf(
			`{"reference_frame":"world","pose":{"x":%f,"y":%f,"z":%f,"o_x":%f,"o_y":%f,"o_z":%f,"theta":%f}}`,
			candidate.X, candidate.Y, candidate.Z, candidate.OX, candidate.OY, candidate.OZ, candidate.ThetaDeg,
		)

		// Compute jump distance from last sent pose.
		var jumpMM float64
		if h.lastSentPose != nil {
			dx := candidate.X - h.lastSentPose.X
			dy := candidate.Y - h.lastSentPose.Y
			dz := candidate.Z - h.lastSentPose.Z
			jumpMM = math.Sqrt(dx*dx + dy*dy + dz*dz)
		}

		if !h.movePending.CompareAndSwap(false, true) {
			h.dropCount.Add(1)
			h.consecutiveDrops.Add(1)
			h.dropsSinceSend.Add(1)
			// Update EWMA for drop rate
			atomicStoreFloat64(&h.ewmaDropRate, 0.05*1.0+0.95*atomicLoadFloat64(&h.ewmaDropRate))
			return
		}
		// Update EWMA with 0 (no drop)
		atomicStoreFloat64(&h.ewmaDropRate, 0.95*atomicLoadFloat64(&h.ewmaDropRate))

		// Capture and reset drop counter for this send.
		dropsSince := h.dropsSinceSend.Swap(0)
		h.consecutiveDrops.Store(0)
		seq := h.frameSeq.Load()

		// Write JSONL send entry (mutex-protected for concurrent ack writes).
		// Includes raw (pre-smoothing) pose and nzz singularity indicator.
		h.writeLog(fmt.Sprintf(
			`{"t":%d,"seq":%d,"x":%f,"y":%f,"z":%f,"o_x":%f,"o_y":%f,"o_z":%f,"theta":%f,`+
				`"raw_x":%f,"raw_y":%f,"raw_z":%f,"raw_ox":%f,"raw_oy":%f,"raw_oz":%f,"raw_theta":%f,"nzz":%f,`+
				`"drops":%d,"jump_mm":%.2f,"dz_filtered":%d}`+"\n",
			now.UnixMilli(), seq, candidate.X, candidate.Y, candidate.Z,
			candidate.OX, candidate.OY, candidate.OZ, candidate.ThetaDeg,
			rawPos[0], rawPos[1], rawPos[2], rawOX, rawOY, rawOZ, rawTheta, nzz,
			dropsSince, jumpMM, dzSince,
		))

		h.lastSentPose = &candidate
		go func() {
			defer h.movePending.Store(false)
			grpcCtx, cancel := context.WithTimeout(ctx, 500*time.Millisecond)
			defer cancel()
			sendStart := time.Now()
			if _, err := h.motionSvc.DoCommand(grpcCtx, map[string]interface{}{
				"teleop_move":    moveReq,
				"component_name": h.teleopComponentName(),
				"seq":            seq,
			}); err != nil {
				grpcDur := time.Since(sendStart)
				h.lastGrpcNanos.Store(grpcDur.Nanoseconds())
				if grpcCtx.Err() == context.DeadlineExceeded {
					h.svc.logger.Warnf("[%s] teleop_move timed out after %s (seq=%d)", h.name, grpcDur, seq)
				} else {
					h.svc.logger.Warnf("[%s] teleop_move err: %v", h.name, err)
				}
				h.errorTimeout = time.Now().Add(errorCooldown)
				h.sendHaptic(0.3, 100)
				if strings.Contains(err.Error(), "not running") {
					// The motion service session is provably gone, so clear teleopActive
					// first and let the claim report teleop:false — no teleop_stop. The
					// claim is what sends the matching stop-capture; without it this path
					// left the owner set wedged for the module's lifetime.
					h.stateMu.Lock()
					h.teleopActive = false
					h.stateMu.Unlock()
					if c, up := h.claimControl("teleop session lost"); up {
						go h.stopTeleop(ctx, c)
					}
				}
			} else {
				grpcDur := time.Since(sendStart)
				h.lastGrpcNanos.Store(grpcDur.Nanoseconds())
				h.writeLog(fmt.Sprintf(
					`{"t":%d,"seq":%d,"event":"ack","grpc_ms":%.3f}`+"\n",
					time.Now().UnixMilli(), seq, float64(grpcDur.Nanoseconds())/1e6,
				))
			}
		}()
	}
}

// atomicLoadFloat64 loads a float64 stored in an atomic.Uint64 via Float64bits encoding.
func atomicLoadFloat64(a *atomic.Uint64) float64 {
	return math.Float64frombits(a.Load())
}

// atomicStoreFloat64 stores a float64 into an atomic.Uint64 via Float64bits encoding.
func atomicStoreFloat64(a *atomic.Uint64, v float64) {
	a.Store(math.Float64bits(v))
}

// toFloat64 extracts a float64 from an interface{} value (gRPC responses return numbers as float64).
func toFloat64(v interface{}) float64 {
	switch n := v.(type) {
	case float64:
		return n
	case float32:
		return float64(n)
	case int64:
		return float64(n)
	case int:
		return float64(n)
	default:
		return 0
	}
}

// writeLog writes a line to the session log file, guarded by logMu.
func (h *teleopHand) writeLog(line string) {
	h.logMu.Lock()
	if h.logWriter != nil {
		_, _ = h.logWriter.WriteString(line)
	}
	h.logMu.Unlock()
}

// flushLog flushes the buffered log writer.
func (h *teleopHand) flushLog() {
	h.logMu.Lock()
	if h.logWriter != nil {
		_ = h.logWriter.Flush()
	}
	h.logMu.Unlock()
}

// controlClaim records what a hand had up at the moment control was claimed, so
// the teardown can run on another goroutine without reading live state. gripID is
// the generation of the grip being torn down, which the sensor uses to recognize a
// stop that arrives after the operator has already re-gripped.
type controlClaim struct {
	capture, teleop bool
	gripID          uint64
}

// claimControl ends this hand's control state and reports what was up. It always
// bumps gripEpoch — even when nothing was up — so a startControl goroutine still
// in flight sees the release and aborts.
//
// This runs on the CALLER's goroutine and the flags are clear before it returns.
// That is deliberate: the control loop checks isControlling immediately after the
// grip-release branch, so deferring the clear would keep sending controller motion
// to the arm after the operator let go.
func (h *teleopHand) claimControl(reason string) (controlClaim, bool) {
	h.stateMu.Lock()
	// Read gripID before the bump: it must name the grip being released, which is
	// the generation the matching start-capture was sent under, not the next one.
	c := controlClaim{
		capture: h.captureActive,
		teleop:  h.teleopActive,
		gripID:  h.gripEpoch,
	}
	h.gripEpoch++
	wasUp := h.isControlling || h.captureActive || h.teleopActive
	h.captureActive, h.teleopActive, h.isControlling = false, false, false
	h.stateMu.Unlock()

	if wasUp {
		h.svc.logger.Infof("[%s] releasing control: %s", h.name, reason)
	}
	return c, wasUp
}

// stopTeleop performs the gRPC and log-file teardown for a claim. It touches none
// of the control flags — claimControl already cleared them — and must never be
// called with stateMu held.
//
// Callers invoke this only when claimControl reported wasUp, which also gates the
// log-file teardown below. That is safe because logFile is created immediately
// after teleopActive is set, so a non-nil logFile always implies a non-empty
// claim. Preserve that coupling or the file handle can be orphaned.
func (h *teleopHand) stopTeleop(ctx context.Context, c controlClaim) {
	if c.capture && h.svc.captureSensor != nil {
		if _, err := h.svc.captureSensor.DoCommand(ctx, map[string]interface{}{
			"stop-capture": h.name,
			"grip":         c.gripID,
		}); err != nil {
			h.svc.logger.Warnf("[%s] capture stop failed: %v", h.name, err)
		}
	}
	if c.teleop && h.motionSvc != nil {
		if _, err := h.motionSvc.DoCommand(ctx, map[string]interface{}{
			"teleop_stop":    true,
			"component_name": h.teleopComponentName(),
		}); err != nil {
			h.svc.logger.Warnf("[%s] teleop_stop: %v", h.name, err)
		} else {
			h.svc.logger.Infof("[%s] teleop_stop sent", h.name)
		}
	}
	if h.logFile != nil {
		h.logMu.Lock()
		if h.logWriter != nil {
			_ = h.logWriter.Flush()
		}
		h.logWriter = nil
		h.logMu.Unlock()
		if err := h.logFile.Close(); err != nil {
			h.svc.logger.Warnf("[%s] failed to close session log: %v", h.name, err)
		}
		h.logFile = nil
		h.svc.logger.Infof("[%s] session log closed", h.name)
	}
}
