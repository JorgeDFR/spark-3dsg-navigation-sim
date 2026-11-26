SHELL := /bin/bash
.DEFAULT_GOAL := help
DOCKER ?= docker
COMPOSE ?= $(DOCKER) compose
PROFILE ?= core
SCENARIO ?= scenarios/validation/corridor_checkpoints.yaml
LAYER ?= PLACES
TEST_SUITE ?= all
export HOST_UID ?= $(shell id -u)
export HOST_GID ?= $(shell id -g)
export SPARK_X11_HOSTNAME ?= $(shell hostname)
compose_profile = $(if $(filter full,$(1)),--profile full)
run_service = $(COMPOSE) $(2) $(call compose_profile,$(1)) run --rm -T --pull never $(3) $(1)
RUN_CORE = $(call run_service,core,,--no-deps)
DESKTOP = $(if $(filter none,$(VISUALIZATION)),,$(if $(DISPLAY),$(wildcard $(or $(XAUTHORITY),$(HOME)/.Xauthority))))
RUN_SCENARIO = $(call run_service,$(PROFILE),$(if $(DESKTOP),-f compose.yaml -f compose.visualization.yaml))
SCENARIO_ARGS = $(if $(VISUALIZATION),--visualization "$(VISUALIZATION)") $(if $(SIMULATOR),--simulator "$(SIMULATOR)") $(if $(HYDRA_CONFIG),--hydra-config "$(HYDRA_CONFIG)")
EDITOR_SCENARIO = $(if $(filter command line environment,$(origin SCENARIO)),$(SCENARIO))
INTEGRATION_PROFILE = $(if $(filter physics,$(TEST_SUITE)),full,$(PROFILE))
INTEGRATION_SUITES = $(if $(filter all,$(TEST_SUITE)),tests/graph tests/planner $(if $(filter full,$(INTEGRATION_PROFILE)),tests/physics),tests/$(TEST_SUITE))

.PHONY: help check-compose build test smoke run edit-scenario validate summarize shell lint interfaces inspect graph-publish test-integration generate-world resave-example-graphs lock-dependencies clean core-only check-profile

help: ## Show available commands
	@awk 'BEGIN {FS=":.*## "} /^[a-zA-Z0-9_-]+:.*## / {printf "  %-16s %s\n", $$1, $$2}' $(MAKEFILE_LIST)

core-only:
	@test "$(PROFILE)" = core || { echo "PROFILE=$(PROFILE) is unavailable. This target uses PROFILE=core." >&2; exit 2; }

check-profile:
	@[[ "$(PROFILE)" =~ ^(core|full)$$ ]] || { echo "Use PROFILE=core or PROFILE=full" >&2; exit 2; }

check-compose: ## Validate headless and desktop Compose configurations
	@$(COMPOSE) --profile full config --quiet
	@$(COMPOSE) -f compose.yaml -f compose.visualization.yaml --profile full config --quiet

build: check-profile ## Build PROFILE=core or PROFILE=full
	@$(COMPOSE) $(call compose_profile,$(PROFILE)) build $(PROFILE)
	@$(COMPOSE) pull --policy missing heracles-db

test: core-only ## Run unit tests, live ROS contracts and mount checks
	@$(RUN_CORE) bash scripts/shell/run_tests.sh

smoke: core-only ## Run the shared scripted validation missions on the minimalist backend
	@$(RUN_CORE) bash scripts/shell/run_smoke.sh

run: check-profile ## Open SCENARIO in RViz by default. Set VISUALIZATION=none for headless runs
	@$(RUN_SCENARIO) bash scripts/shell/run_scenario.sh "$(SCENARIO)" $(SCENARIO_ARGS)

edit-scenario: core-only ## Open the RViz scenario editor with DSG=<container path> or SCENARIO=<path>
	@test -n "$(DSG)$(EDITOR_SCENARIO)" && ! { test -n "$(DSG)" && test -n "$(EDITOR_SCENARIO)"; } || { echo "Set either DSG=<container path> or SCENARIO=<path>." >&2; exit 2; }
	@test -n "$(DISPLAY)" -a -f "$(or $(XAUTHORITY),$(HOME)/.Xauthority)" || { echo "The Scenario Editor requires DISPLAY and an Xauthority file. See the README RViz setup." >&2; exit 2; }
	@$(call run_service,core,-f compose.yaml -f compose.visualization.yaml,$(if $(filter 1,$(EDITOR_CHECK)),,--no-deps)) \
		python3 -m spark_navigation_sim.ros.scenario_editor \
		$(if $(DSG),--dsg "$(DSG)") $(if $(EDITOR_SCENARIO),--scenario "$(patsubst output/%,/home/spark/output/%,$(EDITOR_SCENARIO))") \
		$(if $(filter 1,$(EDITOR_CHECK)),--planner-check)

validate: check-profile ## Validate SCENARIO and its referenced inputs
	@$(call run_service,$(PROFILE),,--no-deps) \
		ros2 run spark_navigation_sim sim_files validate "$(SCENARIO)"

summarize: core-only ## Read a run directory (RUN=output/runs/<id>)
	@test -n "$(RUN)" || { echo "Set RUN=output/runs/<id>" >&2; exit 2; }
	@$(RUN_CORE) ros2 run spark_navigation_sim sim_files summarize "$(patsubst output/%,/home/spark/output/%,$(RUN))"

shell: check-profile ## Open a shell in the selected container
	@$(COMPOSE) $(call compose_profile,$(PROFILE)) run --rm --pull never $(PROFILE) bash

lint: ## Run repository checks (use PYTHON=.venv/bin/python for local lint)
	@$(if $(PYTHON),PYTHON=$(PYTHON) bash scripts/shell/run_lint.sh,$(RUN_CORE) bash scripts/shell/run_lint.sh)

interfaces: core-only ## Generate the installed and live ROS interface report
	@$(RUN_CORE) bash scripts/shell/check_interfaces.sh

inspect: ## Inspect DSG=<container path> using the core image
	@test -n "$(DSG)" || { echo "Set DSG=/home/spark/data/<file>" >&2; exit 2; }
	@$(RUN_CORE) python3 -m spark_navigation_sim.ros.graph_publisher_node inspect "$(DSG)" --layer "$(LAYER)" $(if $(WORLD),--world "$(WORLD)")

graph-publish: ## Publish DSG=<container path> in FRAME using the core image
	@test -n "$(DSG)" -a -n "$(FRAME)" || { echo "Set DSG and FRAME (for example hilbert/map)" >&2; exit 2; }
	@$(RUN_CORE) python3 -m spark_navigation_sim.ros.graph_publisher_node publish "$(DSG)" --frame "$(FRAME)" --layer "$(LAYER)" $(if $(WORLD),--world "$(WORLD)")

test-integration: check-profile ## Run headless integration suites (TEST_SUITE=all, graph, planner or physics)
	@test -z "$(filter-out all graph planner physics,$(TEST_SUITE))" && test "$(words $(TEST_SUITE))" = 1
	@$(call run_service,$(INTEGRATION_PROFILE),,$(if $(filter graph physics,$(TEST_SUITE)),--no-deps)) env TEST_DSG="$(DSG)" bash scripts/shell/run_pytest.sh integration-tests $(if $(filter core,$(INTEGRATION_PROFILE)),-m 'not physics') $(INTEGRATION_SUITES)

generate-world: ## Export an idealized world from DSG
	@test -n "$(DSG)" || { echo "Set DSG=/home/spark/data/<file>" >&2; exit 2; }
	@$(RUN_CORE) python3 -m spark_navigation_sim.io.world_generation "$(DSG)"

resave-example-graphs: ## Reserialize and replace both bundled DSG examples using the core image
	@set -euo pipefail; \
		result=$$(DATA_DIR="$(CURDIR)/data" OUTPUT_DIR="$(CURDIR)/output" \
			$(COMPOSE) run --rm -T --pull never --no-deps \
			-v "$(CURDIR)/scripts/python/resave_example_graphs.py:/tmp/resave_example_graphs.py:ro" \
			core python3 /tmp/resave_example_graphs.py | tail -n 1); \
		[[ "$$result" == /home/spark/output/dsg_resave__* ]]; \
		directory="output/$${result##*/}"; \
		mit=mit_courtyard_ade20k_full_dsg_with_mesh.json; \
		office=uhumans2_office_ade20k_full_dsg_with_mesh.json; \
		test -s "$$directory/$$mit" -a -s "$$directory/$$office"; \
		mv -- "$$directory/$$mit" "$$directory/$$office" data/scenes/examples/; \
		rmdir "$$directory"; \
		echo "Resaved both example graphs as Spark-DSG v1.1.5."

lock-dependencies: ## Resolve the maintainer manifest into a candidate under ./output
	@$(DOCKER) build --target resolver -f docker/Dockerfile.core -t spark-3dsg-navigation-sim:resolver .
	@$(DOCKER) run --rm --user "$(HOST_UID):$(HOST_GID)" --env HOME=/tmp \
		--mount "type=bind,src=$(CURDIR)/dependencies,dst=/manifest,readonly" \
		--mount "type=bind,src=$(CURDIR)/output,dst=/out" \
		spark-3dsg-navigation-sim:resolver bash /tmp/lock_dependencies.sh /manifest/upstreams.repos /out

clean: ## Stop local Compose containers and retain inputs and outputs
	@$(COMPOSE) --profile full down --remove-orphans
