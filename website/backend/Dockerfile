FROM python:3.12-slim AS base

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1

WORKDIR /app

COPY requirements.txt ./
RUN pip install --no-cache-dir -r requirements.txt

COPY . .

# Runs as root: it needs read/write access to the host's docker.sock (bind
# mounted in via docker-compose.yml) to exec into the robot container, and
# matching that socket's host-side group id adds more complexity than this
# project's scope calls for. See the docker-compose.yml comment on `backend`
# for the tradeoff this accepts.

EXPOSE 5050

CMD ["python3", "main.py"]
