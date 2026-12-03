package soarm102

import (
	"context"
	"errors"
	"fmt"

	"github.com/hipsterbrown/feetech-servo/feetech"
	"go.viam.com/rdk/logging"

	"soarm102/internal/busmgr"
	"soarm102/internal/calib"
)

// JointTelemetry is one servo's health readout.
type JointTelemetry struct {
	ID          int     `json:"id"`
	Model       string  `json:"model"`
	Raw         int     `json:"raw_position"`
	Temperature int     `json:"temperature_c"`
	Voltage     float64 `json:"voltage_v"`
	Load        int     `json:"load_permille"`
}

// servoChain is the hardware the arm drives: an ordered set of servos, one per joint.
// The feetech implementation talks to real servos; tests use a fake.
type servoChain interface {
	// Positions returns raw present positions in joint order.
	Positions(ctx context.Context) ([]int, error)
	// SetGoals writes raw goal positions and speeds (counts/s, 0 = servo maximum) in joint order.
	SetGoals(ctx context.Context, goals, speeds []int) error
	SetTorque(ctx context.Context, enabled bool) error
	// SetTorqueLimit caps each servo's output torque, in per mille of its maximum (0-1000).
	SetTorqueLimit(ctx context.Context, permille []int) error
	Telemetry(ctx context.Context) ([]JointTelemetry, error)
	// SetZeroHere rewrites each servo's position offset so its present position reads calib.Center.
	SetZeroHere(ctx context.Context) error
	Close() error
}

type feetechChain struct {
	bus     *feetech.Bus
	release func() error
	group   *feetech.ServoGroup
	servos  []*feetech.Servo
	ids     []int
}

func newFeetechChain(ctx context.Context, port string, baud int, ids []int, logger logging.Logger) (*feetechChain, error) {
	bus, release, err := busmgr.Acquire(port, baud)
	if err != nil {
		return nil, err
	}
	c := &feetechChain{bus: bus, release: release, ids: ids}
	for _, id := range ids {
		s := feetech.NewServo(bus, id, nil)
		num, err := bus.Ping(ctx, id)
		if _, flagged := feetech.ConditionStatus(err); err != nil && !flagged {
			return nil, errors.Join(fmt.Errorf("servo %d on %s did not answer: %w", id, port, err), release())
		}
		if m, ok := feetech.GetModelByNumber(num); ok {
			s.SetModel(m)
		} else {
			// Every STS servo shares the register layout the module uses; keep the STS3215 table.
			logger.Warnf("servo %d reports unknown model number %d; treating it as an STS-series servo", id, num)
		}
		c.servos = append(c.servos, s)
	}
	c.group = feetech.NewServoGroup(bus, c.servos...)
	return c, nil
}

func (c *feetechChain) Positions(ctx context.Context) ([]int, error) {
	// A sync read now and then misses a byte on a busy bus; one retry clears it.
	m, err := c.group.Positions(ctx)
	if err != nil && ctx.Err() == nil {
		m, err = c.group.Positions(ctx)
	}
	if err != nil {
		return nil, err
	}
	out := make([]int, len(c.ids))
	for i, id := range c.ids {
		p, ok := m[id]
		if !ok {
			return nil, fmt.Errorf("no position from servo %d", id)
		}
		out[i] = p
	}
	return out, nil
}

func (c *feetechChain) SetGoals(ctx context.Context, goals, speeds []int) error {
	pos := make(feetech.PositionMap, len(c.ids))
	spd := make(feetech.PositionMap, len(c.ids))
	for i, id := range c.ids {
		pos[id] = goals[i]
		spd[id] = speeds[i]
	}
	return c.group.SetPositionsWithSpeed(ctx, pos, spd)
}

func (c *feetechChain) SetTorque(ctx context.Context, enabled bool) error {
	if enabled {
		return c.group.EnableAll(ctx)
	}
	return c.group.DisableAll(ctx)
}

func (c *feetechChain) SetTorqueLimit(ctx context.Context, permille []int) error {
	proto := c.bus.Protocol()
	data := make(map[int][]byte, len(c.ids))
	for i, id := range c.ids {
		data[id] = proto.EncodeWord(uint16(min(max(permille[i], 0), 1000)))
	}
	return c.bus.SyncWrite(ctx, feetech.RegTorqueLimit.Address, int(feetech.RegTorqueLimit.Size), data)
}

func (c *feetechChain) Telemetry(ctx context.Context) ([]JointTelemetry, error) {
	pos, err := c.Positions(ctx)
	if err != nil {
		return nil, err
	}
	temp, err := c.readRegister(ctx, feetech.RegPresentTemp)
	if err != nil {
		return nil, err
	}
	volt, err := c.readRegister(ctx, feetech.RegPresentVoltage)
	if err != nil {
		return nil, err
	}
	load, err := c.readRegister(ctx, feetech.RegPresentLoad)
	if err != nil {
		return nil, err
	}
	proto := c.bus.Protocol()
	out := make([]JointTelemetry, len(c.ids))
	for i, id := range c.ids {
		t := JointTelemetry{ID: id, Model: c.servos[i].Model().Name, Raw: pos[i]}
		if b := temp[id]; len(b) == 1 {
			t.Temperature = int(b[0])
		}
		if b := volt[id]; len(b) == 1 {
			t.Voltage = float64(b[0]) / 10
		}
		if b := load[id]; len(b) == 2 {
			v := int(proto.DecodeWord(b))
			t.Load = v & 0x3FF
			if v&(1<<10) != 0 {
				t.Load = -t.Load
			}
		}
		out[i] = t
	}
	return out, nil
}

// readRegister sync-reads one register from every servo. ServoGroup.ReadRegister only resolves
// registers for models with their own register table, which the STS models do not have.
func (c *feetechChain) readRegister(ctx context.Context, reg feetech.Register) (map[int][]byte, error) {
	return c.bus.SyncRead(ctx, reg.Address, int(reg.Size), c.ids)
}

func (c *feetechChain) SetZeroHere(ctx context.Context) error {
	if err := c.SetTorque(ctx, false); err != nil {
		return err
	}
	proto := c.bus.Protocol()
	for _, s := range c.servos {
		if err := s.WriteRegister(ctx, "position_offset", proto.EncodeWord(0)); err != nil {
			return fmt.Errorf("servo %d: clear offset: %w", s.ID(), err)
		}
		raw, err := s.Position(ctx)
		if err != nil {
			return fmt.Errorf("servo %d: read position: %w", s.ID(), err)
		}
		off, err := calib.HomingOffset(raw)
		if err != nil {
			return fmt.Errorf("servo %d: %w", s.ID(), err)
		}
		word := calib.EncodeSignMagnitude(off, feetech.RegPositionOffset.SignBit)
		if err := s.WriteRegister(ctx, "position_offset", proto.EncodeWord(word)); err != nil {
			return fmt.Errorf("servo %d: write offset: %w", s.ID(), err)
		}
	}
	return nil
}

func (c *feetechChain) Close() error {
	return c.release()
}
