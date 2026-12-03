package soarm102

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sync"
	"time"

	"go.viam.com/rdk/logging"

	"soarm102/internal/calib"
)

const (
	pollInterval = 20 * time.Millisecond
	// reachedTolerance is how close, in counts (about 1°), a servo must get to count as arrived.
	reachedTolerance = 12
	// settleTime is how long servos must stay still, after the expected travel time, to count as
	// stopped short of the goal (under load, or a gripper closing on an object).
	settleTime = 300 * time.Millisecond
)

// driver moves a servoChain: synchronised moves, waiting for arrival, and holding in place.
// The arm and the gripper each own one.
type driver struct {
	logger logging.Logger
	// speed is the default speed of the fastest servo in a move, in counts per second.
	speed int

	// mu serialises commands to the servos and guards torqueOn.
	mu       sync.Mutex
	chain    servoChain
	n        int
	torqueOn bool
}

func newDriver(chain servoChain, n int, speedDegS float64, logger logging.Logger) *driver {
	return &driver{
		logger: logger,
		speed:  max(1, calib.RadiansToCounts(speedDegS*math.Pi/180)),
		chain:  chain,
		n:      n,
	}
}

func (d *driver) positions(ctx context.Context) ([]int, error) {
	d.mu.Lock()
	defer d.mu.Unlock()
	return d.chain.Positions(ctx)
}

func (d *driver) speeds(speed int) []int {
	s := make([]int, d.n)
	for i := range s {
		s[i] = speed
	}
	return s
}

// moveTo drives all servos to goal so they arrive together, the fastest at speed counts/s.
// It returns the final raw positions.
func (d *driver) moveTo(ctx context.Context, goal []int, speed int) ([]int, error) {
	cur, err := d.positions(ctx)
	if err != nil {
		return nil, err
	}
	maxDelta := 0
	for i := range goal {
		maxDelta = max(maxDelta, absInt(goal[i]-cur[i]))
	}
	if maxDelta <= reachedTolerance {
		return cur, nil
	}
	travel := float64(maxDelta) / float64(speed)
	speeds := make([]int, d.n)
	for i := range goal {
		speeds[i] = max(1, int(math.Ceil(float64(absInt(goal[i]-cur[i]))/travel)))
	}
	if err := d.setGoals(ctx, goal, speeds); err != nil {
		return nil, err
	}
	return d.waitArrived(ctx, goal, time.Duration(travel*float64(time.Second)))
}

// setGoals writes goals, enabling torque first if needed.
func (d *driver) setGoals(ctx context.Context, goal, speeds []int) error {
	d.mu.Lock()
	defer d.mu.Unlock()
	if !d.torqueOn {
		if err := d.enableHoldingLocked(ctx); err != nil {
			return err
		}
	}
	return d.chain.SetGoals(ctx, goal, speeds)
}

// enableHoldingLocked turns torque on with the goal set to the present pose, so the servos do
// not jump to a stale goal. Call with mu held.
func (d *driver) enableHoldingLocked(ctx context.Context) error {
	cur, err := d.chain.Positions(ctx)
	if err != nil {
		return err
	}
	if err := d.chain.SetGoals(ctx, cur, d.speeds(d.speed)); err != nil {
		return err
	}
	if err := d.chain.SetTorque(ctx, true); err != nil {
		return err
	}
	d.torqueOn = true
	return nil
}

// setTorque turns torque on (holding the present pose) or off.
func (d *driver) setTorque(ctx context.Context, on bool) error {
	d.mu.Lock()
	defer d.mu.Unlock()
	if on {
		return d.enableHoldingLocked(ctx)
	}
	if err := d.chain.SetTorque(ctx, false); err != nil {
		return err
	}
	d.torqueOn = false
	return nil
}

func (d *driver) isTorqueOn() bool {
	d.mu.Lock()
	defer d.mu.Unlock()
	return d.torqueOn
}

// waitArrived blocks until every servo is within tolerance of goal, or the servos have stopped
// after the expected travel time, and returns the final positions. A cancelled context stops
// the servos where they are.
func (d *driver) waitArrived(ctx context.Context, goal []int, travel time.Duration) ([]int, error) {
	start := time.Now()
	deadline := start.Add(3*travel + 5*time.Second)
	var last []int
	stillSince := time.Time{}
	for {
		select {
		case <-ctx.Done():
			return nil, d.stopWith(ctx.Err())
		case <-time.After(pollInterval):
		}
		cur, err := d.positions(ctx)
		if err != nil {
			return nil, err
		}
		worst := 0
		for i := range goal {
			worst = max(worst, absInt(goal[i]-cur[i]))
		}
		if worst <= reachedTolerance {
			return cur, nil
		}
		now := time.Now()
		if last != nil && equalWithin(cur, last, 1) {
			if stillSince.IsZero() {
				stillSince = now
			}
			if now.Sub(start) > travel && now.Sub(stillSince) >= settleTime {
				d.logger.Debugf("stopped %.1f° from the goal", calib.CountsToRadians(worst)*180/math.Pi)
				return cur, nil
			}
		} else {
			stillSince = time.Time{}
		}
		last = cur
		if now.After(deadline) {
			return nil, d.stopWith(fmt.Errorf("did not reach the goal within %v, %.1f° off",
				now.Sub(start).Round(time.Millisecond), calib.CountsToRadians(worst)*180/math.Pi))
		}
	}
}

// stopWith holds the servos where they are and returns err.
func (d *driver) stopWith(err error) error {
	// The caller's context may be cancelled already; stopping must still go out.
	ctx, cancel := context.WithTimeout(context.Background(), time.Second)
	defer cancel()
	return errors.Join(err, d.holdHere(ctx))
}

// holdHere sets the goal to the present pose, if torque is on.
func (d *driver) holdHere(ctx context.Context) error {
	d.mu.Lock()
	defer d.mu.Unlock()
	if !d.torqueOn {
		return nil
	}
	cur, err := d.chain.Positions(ctx)
	if err != nil {
		return err
	}
	return d.chain.SetGoals(ctx, cur, d.speeds(d.speed))
}

func sleepUntil(ctx context.Context, t time.Time) error {
	d := time.Until(t)
	if d <= 0 {
		return ctx.Err()
	}
	select {
	case <-ctx.Done():
		return ctx.Err()
	case <-time.After(d):
		return nil
	}
}

func absInt(v int) int {
	if v < 0 {
		return -v
	}
	return v
}

func equalWithin(a, b []int, tol int) bool {
	for i := range a {
		if absInt(a[i]-b[i]) > tol {
			return false
		}
	}
	return true
}
