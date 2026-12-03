# Linting & Static Checks

This document describes how to run the frontend and backend linters, format checks, and automated test suites with Docker Compose or locally.

## Frontend (`website/frontend`)

### With Docker Compose

From the `website/` directory:

```bash
# ESLint (Angular + TypeScript rules, zero warnings allowed)
docker compose run --rm frontend npm run lint

# Prettier formatting check
docker compose run --rm frontend npx prettier --check "src/**/*.{ts,html,scss}"

# Unit tests (Vitest)
docker compose run --rm frontend npm test -- --watch=false
```

### Locally (inside `website/frontend/`)

```bash
npm ci
npm run lint
npx prettier --check "src/**/*.{ts,html,scss}"
npx prettier --write "src/**/*.{ts,html,scss}"   # auto-format in place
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
python3 -m pytest
```
