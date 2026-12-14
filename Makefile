PYTHON ?= python3
PY := .venv/bin/python
SPEED ?= 1

.PHONY: demo apartment setup web test check ros
demo: setup web
	$(PY) -m rharness --backend relay --speed $(SPEED) $(if $(SEED),--seed $(SEED))

apartment: setup web
	$(PY) -m rharness --backend sim --speed $(SPEED)

setup: .venv/.installed
.venv/.installed: pyproject.toml
	$(PYTHON) -m venv .venv
	$(PY) -m pip install -e '.[sim,test]'
	touch $@

web: web/dist/index.html
web/dist/index.html: web/package-lock.json web/package.json web/index.html web/src/* web/public/* web/vite.config.mts web/tsconfig.json
	npm --prefix web ci --no-audit --no-fund
	npm --prefix web run build

test: setup
	$(PY) -m pytest

check: setup web
	npm --prefix web test
	.venv/bin/ruff check rharness tests ros2/src
	.venv/bin/ruff format --check rharness tests ros2/src
	$(PY) -m pytest --cov=rharness --cov-report=term-missing

ros: web
	python3 -m rharness --backend ros
