ROOT := $(CURDIR)
RUA := $(ROOT)/vendor/rua
FIXTURE := $(RUA)/examples/mujoco_sim
BIN := $(FIXTURE)/.venv/bin

.PHONY: setup station plant demo snapshot
setup:
	git submodule update --init vendor/rua
	uvx --from uv==0.13.10 uv sync --project "$(FIXTURE)" --locked --python 3.13
	"$(BIN)/python" simulation/prepare_assets.py

station plant:
	"$(BIN)/python" -m simulation.launch $@

demo:
	"$(BIN)/python" -m simulation.rehearse

# A cold renderer can exceed the media deadline on its first frame.
snapshot:
	@for view in overview wrist; do \
	  "$(BIN)/hebbian-rua" --server http://127.0.0.1:8892 camera snapshot "sim_$$view" --out "runs/$$view.jpg" || \
	  "$(BIN)/hebbian-rua" --server http://127.0.0.1:8892 camera snapshot "sim_$$view" --out "runs/$$view.jpg" || exit 1; \
	done

.PHONY: agent-setup agent-smoke agent-listen
agent-setup: setup
	git submodule update --init vendor/robotics-antigravity-plugin
	uvx --from uv==0.13.10 uv sync --locked --python 3.13
	.venv/bin/python -m application.setup_skills
	.venv/bin/python -m simulation.launch prepare

agent-smoke:
	.venv/bin/python -m application.smoke
	.venv/bin/python -m application.workflow --fixture --offline

agent-listen:
	.venv/bin/python -m application.workflow $(if $(CAMERA),--camera "$(CAMERA)") $(if $(OVERVIEW_CAMERA),--overview-camera "$(OVERVIEW_CAMERA)") $(if $(SURVEY),--survey "$(SURVEY)")

.PHONY: agent-demo
agent-demo:
	.venv/bin/python -m web_controls --wrist-control simulation --port 8788 --session demo-scoop-lab
