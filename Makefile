PYTHON ?= python3
PY := .venv/bin/python
SPEED ?= 1

.PHONY: demo example bench setup web wheel packaging-check test check ros
demo: setup web
	$(PY) -m rharness --speed $(SPEED) $(if $(SEED),--seed $(SEED)) $(if $(FLEET),--fleet $(FLEET))

example: setup web
	$(PY) -m rharness --backend examples.custom_robot:CartBackend --site examples/site.json

bench: setup
	$(PY) -m benchmarks.run --seeds 0-31 --evidence --out benchmark-results/reference

setup: .venv/.installed
.venv/.installed: pyproject.toml
	test -x $(PY) || $(PYTHON) -m venv .venv
	$(PY) -m pip install -e '.[sim,test]'
	touch $@

web: web/dist/index.html
web/node_modules/.installed: web/package-lock.json web/package.json
	npm --prefix web ci --no-audit --no-fund
	touch $@

web/dist/index.html: web/node_modules/.installed web/index.html web/notices.mjs web/src/* web/public/* web/vite.config.mts web/tsconfig.json
	npm --prefix web run build
	touch $@

wheel: setup web
	@set -eu; temp=$$(mktemp -d "$${TMPDIR:-/tmp}/rharness-wheel.XXXXXX"); trap 'rm -rf "$$temp"' EXIT; \
		mkdir -p "$$temp/project/rharness" "$$temp/wheels"; \
		cp pyproject.toml README.md LICENSE "$$temp/project/"; \
		cp rharness/*.py "$$temp/project/rharness/"; \
		mkdir -p "$$temp/project/rharness/sim"; \
		cp rharness/sim/*.py "$$temp/project/rharness/sim/"; \
		cp -R rharness/sim/assets "$$temp/project/rharness/sim/"; \
		mkdir -p "$$temp/project/rharness/web"; \
		cp -R web/dist "$$temp/project/rharness/web/"; \
		$(PY) -m pip wheel --no-deps "$$temp/project" --wheel-dir "$$temp/wheels"; \
		mkdir -p dist; cp "$$temp"/wheels/rharness-*.whl dist/

packaging-check: wheel
	$(PY) scripts/verify_wheel.py dist

test: setup
	$(PY) -m pytest

check: setup web
	npm --prefix web test
	.venv/bin/ruff check rharness tests benchmarks examples scripts ros2/src
	.venv/bin/ruff format --check rharness tests benchmarks examples scripts ros2/src
	$(PY) -m pytest --cov=rharness --cov-report=term-missing

ros: web
	python3 -m rharness --backend ros
