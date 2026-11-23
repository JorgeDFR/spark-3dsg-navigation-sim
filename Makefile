SHELL := /bin/bash
.DEFAULT_GOAL := help
DOCKER ?= docker
COMPOSE ?= $(DOCKER) compose
PROFILE ?= core
SCENARIO ?= scenarios/static_follow.yaml
LAYER ?= PLACES
GOAL_WAYPOINT ?= c
WORLD_MODE ?= mesh
export HOST_UID ?= $(shell id -u)
export HOST_GID ?= $(shell id -g)
RUN_PLANNER = $(COMPOSE) --profile planner run --rm -T --pull never planner
PLANNER_ARGS = --goal-waypoint "$(GOAL_WAYPOINT)" $(if $(WORLD),--world "$(WORLD)") $(if $(DSG),--dsg "$(DSG)")
RUN_GRAPH = $(COMPOSE) --profile graph run --rm -T --pull never graph
RUN_CORE = $(COMPOSE) --profile core run --rm -T --pull never core

.PHONY: help check-compose build test smoke run validate summarize shell lint interfaces inspect graph-publish test-integration generate-world test-mapping-world resave-example-graphs lock-dependencies clean core-only

help: ## Show available commands
	@awk 'BEGIN {FS=":.*## "} /^[a-zA-Z0-9_-]+:.*## / {printf "  %-16s %s\n", $$1, $$2}' $(MAKEFILE_LIST)

core-only:
	@test "$(PROFILE)" = core || { echo "PROFILE=$(PROFILE) is unavailable. This target uses PROFILE=core." >&2; exit 2; }

check-compose: ## Validate the Compose configuration
	@$(COMPOSE) --profile core --profile graph --profile planner config --quiet

build: ## Build PROFILE=core, graph or planner
	@[[ "$(PROFILE)" =~ ^(core|graph|planner)$$ ]] || { echo "PROFILE=$(PROFILE) is unavailable." >&2; exit 2; }
	@$(COMPOSE) --profile $(PROFILE) build $(PROFILE)

test: core-only ## Run unit tests, live ROS contracts and mount checks
	@$(RUN_CORE) bash scripts/shell/run_tests.sh

smoke: core-only ## Run the finite static and blocked-route ROS scenarios
	@$(RUN_CORE) bash scripts/shell/run_smoke.sh

run: ## Run SCENARIO in core or one navigation goal in planner
ifeq ($(PROFILE),planner)
	@$(RUN_PLANNER) timeout --kill-after=10s 200s python3 -m spark_navigation_sim.ros.planner_runner $(PLANNER_ARGS)
else
	@test "$(PROFILE)" = core || { echo "Use PROFILE=core or PROFILE=planner" >&2; exit 2; }
	@$(RUN_CORE) bash scripts/shell/run_scenario.sh "$(SCENARIO)"
endif

validate: core-only ## Validate SCENARIO and its referenced inputs
	@$(RUN_CORE) ros2 run spark_navigation_sim sim_files validate "$(SCENARIO)"

summarize: core-only ## Read a run directory (RUN=output/runs/<id>)
	@test -n "$(RUN)" || { echo "Set RUN=output/runs/<id>" >&2; exit 2; }
	@$(RUN_CORE) ros2 run spark_navigation_sim sim_files summarize "$(patsubst output/%,/home/spark/output/%,$(RUN))"

shell: core-only ## Open a shell in the core container
	@$(COMPOSE) --profile core run --rm --pull never core bash

lint: ## Run repository checks (use PYTHON=.venv/bin/python for local lint)
	@$(if $(PYTHON),PYTHON=$(PYTHON) bash scripts/shell/run_lint.sh,$(RUN_CORE) bash scripts/shell/run_lint.sh)

interfaces: core-only ## Generate the installed and live ROS interface report
	@$(RUN_CORE) bash scripts/shell/check_interfaces.sh

inspect: ## Inspect DSG=<container path> using the graph image
	@test -n "$(DSG)" || { echo "Set DSG=/home/spark/data/<file>" >&2; exit 2; }
	@$(RUN_GRAPH) python3 -m spark_navigation_sim.ros.graph_publisher_node inspect "$(DSG)" --layer "$(LAYER)" $(if $(WORLD),--world "$(WORLD)")

graph-publish: ## Publish DSG=<container path> in FRAME using the graph image
	@test -n "$(DSG)" -a -n "$(FRAME)" || { echo "Set DSG and FRAME (for example hilbert/map)" >&2; exit 2; }
	@$(RUN_GRAPH) python3 -m spark_navigation_sim.ros.graph_publisher_node publish "$(DSG)" --frame "$(FRAME)" --layer "$(LAYER)" $(if $(WORLD),--world "$(WORLD)")

test-integration: ## Verify graph replay or author-fork planning in Docker
ifeq ($(PROFILE),planner)
	@$(MAKE) run PROFILE=planner
else
	@test "$(PROFILE)" = graph || { echo "Use PROFILE=graph or PROFILE=planner" >&2; exit 2; }
	@$(RUN_GRAPH) env TEST_DSG="$(DSG)" python3 -m pytest -p no:cacheprovider -q tests/graph
endif

generate-world: ## Export a one-edge world from DSG and FLOOR_Z
	@test -n "$(DSG)" -a -n "$(FLOOR_Z)" || { echo "Set DSG and FLOOR_Z" >&2; exit 2; }
	@$(RUN_GRAPH) python3 -m spark_navigation_sim.io.world_generation "$(DSG)" --floor-z "$(FLOOR_Z)" --mode "$(WORLD_MODE)"

test-mapping-world: ## Generate a mesh-checked world and execute a planner goal against it
	@test -n "$(DSG)" -a -n "$(FLOOR_Z)" || { echo "Set DSG and FLOOR_Z" >&2; exit 2; }
	@$(RUN_PLANNER) bash -ec 'world=$$(python3 -m spark_navigation_sim.io.world_generation "$$1" --floor-z "$$2"); echo "World: $$world"; exec timeout --kill-after=10s 200s python3 -m spark_navigation_sim.ros.planner_runner --dsg "$$1" --world "$$world" --goal-waypoint goal' -- "$(DSG)" "$(FLOOR_Z)"

resave-example-graphs: ## Reserialize and replace both bundled DSG examples using the graph image
	@set -euo pipefail; \
		result=$$(DATA_DIR="$(CURDIR)/data" OUTPUT_DIR="$(CURDIR)/output" \
			$(COMPOSE) --profile graph run --rm -T --pull never \
			-v "$(CURDIR)/scripts/python/resave_example_graphs.py:/tmp/resave_example_graphs.py:ro" \
			graph python3 /tmp/resave_example_graphs.py | tail -n 1); \
		[[ "$$result" == /home/spark/output/dsg_resave__* ]]; \
		directory="output/$${result##*/}"; \
		mit=mit_courtyard_ade20k_full_dsg_with_mesh.json; \
		office=uhumans2_office_ade20k_full_dsg_with_mesh.json; \
		test -s "$$directory/$$mit" -a -s "$$directory/$$office"; \
		mv -- "$$directory/$$mit" "$$directory/$$office" data/examples/; \
		rmdir "$$directory"; \
		echo "Resaved both example graphs as Spark-DSG v1.1.5."

lock-dependencies: ## Resolve the maintainer manifest into a candidate under ./output
	@$(DOCKER) build --target resolver -f docker/Dockerfile.core -t spark-3dsg-navigation-sim:resolver .
	@$(DOCKER) run --rm --user "$(HOST_UID):$(HOST_GID)" --env HOME=/tmp \
		--mount "type=bind,src=$(CURDIR)/dependencies,dst=/manifest,readonly" \
		--mount "type=bind,src=$(CURDIR)/output,dst=/out" \
		spark-3dsg-navigation-sim:resolver bash /tmp/lock_dependencies.sh /manifest/upstreams.repos /out

clean: ## Stop local Compose containers and retain inputs and outputs
	@$(COMPOSE) --profile core down --remove-orphans
