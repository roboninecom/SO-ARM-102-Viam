// Package busmgr shares one Feetech serial bus between the components that use the same port,
// such as the arm (servos 1-5) and the gripper (servo 6).
package busmgr

import (
	"fmt"
	"sync"

	"github.com/hipsterbrown/feetech-servo/feetech"
)

// ModelSTS3235 is the STS3235 used in the follower's base and wrist flex joints. It shares the
// STS3215 register layout; feetech-servo does not ship it, so it is registered here.
var ModelSTS3235 = func() feetech.Model {
	m := feetech.ModelSTS3215
	m.Name = "sts3235"
	m.Number = 2057
	return m
}()

func init() {
	feetech.RegisterModel(&ModelSTS3235)
}

type entry struct {
	bus  *feetech.Bus
	baud int
	refs int
}

var (
	mu    sync.Mutex
	buses = map[string]*entry{}
)

// Acquire returns the bus for port, opening it on first use. Call the returned release
// function once when done; the port closes after its last user releases it.
func Acquire(port string, baud int) (*feetech.Bus, func() error, error) {
	mu.Lock()
	defer mu.Unlock()
	e, ok := buses[port]
	if ok && e.baud != baud {
		return nil, nil, fmt.Errorf("port %s is already open at %d baud, not %d", port, e.baud, baud)
	}
	if !ok {
		bus, err := feetech.NewBus(feetech.BusConfig{Port: port, BaudRate: baud, Protocol: feetech.ProtocolSTS})
		if err != nil {
			return nil, nil, err
		}
		e = &entry{bus: bus, baud: baud}
		buses[port] = e
	}
	e.refs++
	var once sync.Once
	release := func() error {
		var err error
		once.Do(func() {
			mu.Lock()
			defer mu.Unlock()
			e.refs--
			if e.refs == 0 {
				delete(buses, port)
				err = e.bus.Close()
			}
		})
		return err
	}
	return e.bus, release, nil
}
