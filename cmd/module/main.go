package main

import (
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/module"
	"go.viam.com/rdk/resource"

	"soarm102"
)

func main() {
	module.ModularMain(
		resource.APIModel{API: arm.API, Model: soarm102.Arm},
		resource.APIModel{API: gripper.API, Model: soarm102.Gripper},
	)
}
