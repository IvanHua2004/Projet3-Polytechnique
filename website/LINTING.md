# Linting & Static Checks (R.Q.1)

This document describes how to run the frontend and backend linters, format checks, and automated test suites with Docker Compose or locally.

## Frontend (`website/frontend`)

### With Docker Compose

From the `website/` directory:

```bash
# ESLint (Angular + TypeScript rules, zero warnings allowed)
docker compose run --rm frontend npm run lint

# Prettier formatting check (enforced in GitLab CI)
docker compose run --rm frontend npm run format:check

# Auto-format all TypeScript, HTML, and SCSS files in place
docker compose run --rm frontend npm run format

# Unit tests (Vitest)
docker compose run --rm frontend npm test -- --watch=false
```

### Locally (inside `website/frontend/`, Node.js >= 22.22.3)

```bash
npm ci
npm run lint
npm run format:check
npm run format                  # auto-format in place
npm test -- --watch=false
```

## Backend (`website/backend`)

### With Docker Compose

From the `website/` directory:

```bash
# Ruff linter (configured in backend/pyproject.toml)
docker compose run --rm backend python3 -m ruff check .

# Bytecode syntax verification and unit tests (pytest)
docker compose run --rm backend python3 -m compileall -q .
docker compose run --rm backend python3 -m pytest
```

### Locally (inside `website/backend/`)

```bash
python3 -m ruff check .
python3 -m compileall -q .
python3 -m pytest
```
