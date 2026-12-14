IMAGE ?= ros2-sim-starter
GOAL_X ?= 2.4
GOAL_Y ?= 0.0
RTF ?= 1.0

.PHONY: build test sim shell demo-gif

build:            ## Build the Docker image (ROS 2 Jazzy + MuJoCo)
	docker build -t $(IMAGE) .

test: build       ## Run unit, lint and simulation integration tests
	docker run --rm $(IMAGE) bash -c "cd /ws && colcon test --return-code-on-test-failure; rc=\$$?; colcon test-result --verbose; exit \$$rc"

sim: build        ## Run the sim + controller:  make sim GOAL_X=-2 GOAL_Y=2.4 RTF=2
	docker run --rm -it $(IMAGE) ros2 launch sim_starter sim.launch.py \
		goal_x:=$(GOAL_X) goal_y:=$(GOAL_Y) realtime_factor:=$(RTF)

shell: build      ## Open a shell with the workspace sourced
	docker run --rm -it $(IMAGE) bash

demo-gif: build   ## Render a top-down demo animation to media/out/demo.gif
	mkdir -p media/out
	docker run --rm -v $(PWD)/tools:/tools:ro -v $(PWD)/media/out:/out $(IMAGE) bash -c \
		"apt-get update -qq && apt-get install -y -qq python3-matplotlib >/dev/null && python3 /tools/render_demo.py /out/demo.gif"
