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
