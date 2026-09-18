# Linting

This document describes how to run the frontend and backend linters with Docker Compose.

## Frontend

From the `website` directory:

```bash
docker compose run --rm frontend npm run lint
```

The frontend lint command runs ESLint with zero warnings allowed.

## Backend

From the `website` directory:

```bash
docker compose run --rm backend python3 -m ruff check
```
