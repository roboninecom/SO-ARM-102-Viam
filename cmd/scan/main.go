// Command scan lists the servos on a bus without moving them: ID, model, position, voltage, temperature.
package main

import (
	"context"
	"flag"
	"fmt"
	"log"
	"time"

	"github.com/hipsterbrown/feetech-servo/feetech"

	"soarm102/internal/busmgr"
)

func main() {
	port := flag.String("port", "/dev/ttyACM0", "serial port")
	baud := flag.Int("baud", 1000000, "baud rate")
	maxID := flag.Int("max-id", 10, "highest ID to ping")
	flag.Parse()

	bus, release, err := busmgr.Acquire(*port, *baud)
	if err != nil {
		log.Fatal(err)
	}
	defer func() { _ = release() }()
	ctx, cancel := context.WithTimeout(context.Background(), 20*time.Second)
	defer cancel()

	found, err := bus.Scan(ctx, 1, *maxID)
	if err != nil {
		log.Printf("scan: %v", err)
	}
	if len(found) == 0 {
		fmt.Println("no servos answered")
		return
	}
	for _, f := range found {
		s := feetech.NewServo(bus, f.ID, nil)
		_ = s.DetectModel(ctx)
		pos, perr := s.Position(ctx)
		volt, _ := s.Voltage(ctx)
		temp, _ := s.Temperature(ctx)
		torque, _ := s.TorqueEnabled(ctx)
		off, _ := s.ReadRegister(ctx, "position_offset")
		fmt.Printf("id %d  model %-8s (#%d)  position %4d (err %v)  %.1f V  %d °C  torque %v  offset_raw %v\n",
			f.ID, s.Model().Name, f.ModelNumber, pos, perr, float64(volt)/10, temp, torque, off)
	}
}
