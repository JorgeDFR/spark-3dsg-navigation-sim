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
RUN_SCENARIO = $(call run_service,$(PROFILE),$(if $(DESKTOP),-f compose.yaml -f docker/compose.visualization.yaml))
FOLLOWER_ARGS = $(if $(PATH_FOLLOWER),--path-follower "$(PATH_FOLLOWER)") $(if $(SMOOTHNESS),--smoothness "$(SMOOTHNESS)")
SCENARIO_ARGS = $(if $(VISUALIZATION),--visualization "$(VISUALIZATION)") $(if $(SIMULATOR),--simulator "$(SIMULATOR)") $(if $(HYDRA_CONFIG),--hydra-config "$(HYDRA_CONFIG)") \
	$(FOLLOWER_ARGS) \
	$(if $(PHYSICS_CONFIG),--physics-config "$(PHYSICS_CONFIG)")
CHAT_AGENT_CONFIG ?= config/chat/agent_config.yaml
CHAT_ROS_DOMAIN_ID ?= 43
CHAT_BOLT_PORT ?= 17688
CHAT_SCENE = $(or $(if $(filter command line environment,$(origin SCENARIO)),$(SCENARIO)),scenarios/chat/office.yaml)
CHAT_SIMULATOR = $(or $(SIMULATOR),minimalist)
CHAT_PROFILE = $(if $(filter physics,$(CHAT_SIMULATOR)),full,$(PROFILE))
CHAT_COMPOSE = HERACLES_BOLT_PORT="$(CHAT_BOLT_PORT)" ROS_DOMAIN_ID="$(CHAT_ROS_DOMAIN_ID)" \
	$(COMPOSE) -p spark-chat -f compose.yaml -f docker/compose.chat.yaml
EDITOR_SCENARIO = $(if $(filter command line environment,$(origin SCENARIO)),$(SCENARIO))
INTEGRATION_PROFILE = $(if $(filter physics,$(TEST_SUITE)),full,$(PROFILE))
INTEGRATION_SUITES = $(if $(filter all,$(TEST_SUITE)),tests/graph tests/planner $(if $(filter full,$(INTEGRATION_PROFILE)),tests/physics),tests/$(TEST_SUITE))

.PHONY: build-chat chat clean-chat help check-compose build test smoke run edit-dsg edit-scenario validate summarize shell lint interfaces inspect graph-publish test-integration generate-world resave-graph lock-dependencies clean core-only check-profile check-chat

help: ## Show available commands
	@awk 'BEGIN {FS=":.*## "} /^[a-zA-Z0-9_-]+:.*## / {printf "  %-16s %s\n", $$1, $$2}' $(MAKEFILE_LIST)

core-only:
	@test "$(PROFILE)" = core || { echo "PROFILE=$(PROFILE) is unavailable. This target uses PROFILE=core." >&2; exit 2; }

check-profile:
	@[[ "$(PROFILE)" =~ ^(core|full)$$ ]] || { echo "Use PROFILE=core or PROFILE=full" >&2; exit 2; }

check-chat: check-profile
	@[[ "$(CHAT_SIMULATOR)" =~ ^(minimalist|physics)$$ ]] || { echo "Use SIMULATOR=minimalist or SIMULATOR=physics for chat" >&2; exit 2; }

check-compose: ## Validate headless, desktop, and chat Compose configurations
	@$(COMPOSE) --profile full config --quiet
	@$(COMPOSE) -f compose.yaml -f docker/compose.visualization.yaml --profile full config --quiet
	@$(CHAT_COMPOSE) -f docker/compose.visualization.yaml --profile full config --quiet

build: check-profile ## Build PROFILE=core or PROFILE=full
	@$(COMPOSE) $(call compose_profile,$(PROFILE)) build $(PROFILE)
	@$(COMPOSE) pull --policy missing heracles-db

test: core-only ## Run unit tests, live ROS contracts and mount checks
	@$(RUN_CORE) bash scripts/shell/run_tests.sh

smoke: core-only ## Run the shared scripted validation missions on the minimalist backend
	@$(RUN_CORE) bash scripts/shell/run_smoke.sh

run: check-profile ## Open SCENARIO in RViz by default. Set VISUALIZATION=none for headless runs
	@$(RUN_SCENARIO) bash scripts/shell/run_scenario.sh "$(SCENARIO)" $(SCENARIO_ARGS)

build-chat: check-chat ## Build chat for SIMULATOR=minimalist (default) or physics
	@$(CHAT_COMPOSE) $(call compose_profile,$(CHAT_PROFILE)) build $(CHAT_PROFILE)
	@$(CHAT_COMPOSE) pull --policy missing heracles-db

chat: check-chat ## Start chat and RViz with SIMULATOR=minimalist (default) or physics
	@test -n "$(DISPLAY)" -a -f "$(or $(XAUTHORITY),$(HOME)/.Xauthority)" || { echo "The chat interface requires DISPLAY and an Xauthority file. See the README RViz setup." >&2; exit 2; }
	@$(CHAT_COMPOSE) -f docker/compose.visualization.yaml $(call compose_profile,$(CHAT_PROFILE)) run --rm --pull never --name spark-chat-session $(CHAT_PROFILE) \
		python3 -m spark_navigation_sim.ros.chat_runner "$(patsubst output/%,/home/spark/output/%,$(CHAT_SCENE))" --agent-config "$(CHAT_AGENT_CONFIG)" \
		--simulator "$(CHAT_SIMULATOR)" $(FOLLOWER_ARGS) $(if $(HYDRA_CONFIG),--hydra-config "$(HYDRA_CONFIG)")

clean-chat: ## Stop the chat Neo4j sidecar and keep session results
	@$(CHAT_COMPOSE) --profile full down

edit-dsg: export DSG := $(DSG)
edit-dsg: core-only ## Edit object boxes and add objects in RViz with DSG=<container path>
	@test -n "$$DSG" || { echo "Set DSG to a graph path inside the container, for example DSG=/home/spark/data/scenes/my_scene.json." >&2; exit 2; }
	@test -n "$(DISPLAY)" -a -f "$(or $(XAUTHORITY),$(HOME)/.Xauthority)" || { echo "The graph editor requires DISPLAY and an Xauthority file. See the README RViz setup." >&2; exit 2; }
	@COMPOSE_PROGRESS=quiet $(call run_service,core,-f compose.yaml -f docker/compose.visualization.yaml,--no-deps) \
		python3 -m visualization.spark_dsg_editor "$$DSG"

edit-scenario: core-only ## Open the RViz scenario editor with DSG=<container path> or SCENARIO=<path>
	@test -n "$(DSG)$(EDITOR_SCENARIO)" && ! { test -n "$(DSG)" && test -n "$(EDITOR_SCENARIO)"; } || { echo "Set either DSG=<container path> or SCENARIO=<path>." >&2; exit 2; }
	@test -n "$(DISPLAY)" -a -f "$(or $(XAUTHORITY),$(HOME)/.Xauthority)" || { echo "The Scenario Editor requires DISPLAY and an Xauthority file. See the README RViz setup." >&2; exit 2; }
	@$(call run_service,core,-f compose.yaml -f docker/compose.visualization.yaml,$(if $(filter 1,$(EDITOR_CHECK)),,--no-deps)) \
		python3 -m spark_navigation_sim.ros.scenario_editor \
		$(if $(DSG),--dsg "$(DSG)") $(if $(EDITOR_SCENARIO),--scenario "$(patsubst output/%,/home/spark/output/%,$(EDITOR_SCENARIO))") \
		$(if $(filter 1,$(EDITOR_CHAT)),--chat) $(if $(WORLD_MODE),--world-mode "$(WORLD_MODE)") \
		$(if $(FOOTPRINT_RADIUS_M),--footprint-radius-m "$(FOOTPRINT_RADIUS_M)") \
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

generate-world: ## Export a mesh-aware world from DSG (WORLD_MODE=legacy for direct export)
	@test -n "$(DSG)" || { echo "Set DSG=/home/spark/data/<file>" >&2; exit 2; }
	@$(RUN_CORE) python3 -m spark_navigation_sim.io.world_generation "$(DSG)" \
		--mode "$(or $(WORLD_MODE),mesh_aware)" $(if $(FOOTPRINT_RADIUS_M),--footprint-radius-m "$(FOOTPRINT_RADIUS_M)")

resave-graph: export DSG := $(DSG)
resave-graph: ## Update DSG=<host path> in place using the core image's Spark-DSG encoder
	@set -euo pipefail; \
		if ! source=$$(realpath -e -- "$$DSG" 2>/dev/null) || [[ ! -f "$$source" || ! -r "$$source" ]]; then \
			echo "Set DSG to a readable host graph file." >&2; exit 2; \
		fi; \
		case "$${source##*/}" in \
			*.json|*.bson|*.sparkdsg) extension=".$${source##*.}" ;; \
			?*.*) echo "Expected .json, .bson, .sparkdsg, or an extensionless binary graph." >&2; exit 2 ;; \
			*) extension=.sparkdsg ;; \
		esac; \
		staging=$$(mktemp -d "$(CURDIR)/output/dsg_resave.XXXXXX"); \
		replacement=; \
		trap 'rm -rf -- "$$staging"; if [[ -n "$$replacement" ]]; then rm -f -- "$$replacement"; fi' EXIT; \
		OUTPUT_DIR="$$staging" $(call run_service,core,,--no-deps \
			-v "$$source:/tmp/input$$extension:ro" \
			-v "$(CURDIR)/scripts/python/resave_graph.py:/tmp/resave_graph.py:ro") \
			python3 /tmp/resave_graph.py "/tmp/input$$extension" "/home/spark/output/graph$$extension"; \
		replacement=$$(mktemp "$${source%/*}/.dsg_resave.XXXXXX"); \
		cp -- "$$staging/graph$$extension" "$$replacement"; \
		chmod --reference="$$source" -- "$$replacement"; \
		mv -fT -- "$$replacement" "$$source"; \
		printf 'Resaved %s\n' "$$source"

lock-dependencies: ## Resolve tracked JorgeDFR branches into a candidate under ./output
	@mkdir -p "$(CURDIR)/output"
	@$(DOCKER) build --target resolver -f docker/Dockerfile.core -t spark-3dsg-navigation-sim:resolver .
	@$(DOCKER) run --rm --user "$(HOST_UID):$(HOST_GID)" --env HOME=/tmp \
		--mount "type=bind,src=$(CURDIR)/dependencies,dst=/manifest,readonly" \
		--mount "type=bind,src=$(CURDIR)/output,dst=/out" \
		spark-3dsg-navigation-sim:resolver bash /tmp/lock_dependencies.sh /manifest/upstreams.repos /out

clean: ## Stop local Compose containers and retain inputs and outputs
	@$(COMPOSE) --profile full down --remove-orphans
