# Zero-Shot scenario generator. Same pinned base image as the starter kit; nothing else is
# downloaded during the build and no package is installed.
FROM python:3.11.18-slim@sha256:ffe4b0c76963e64f05484d74dbb3f67fad1effcf3c5c22c2235f0fafc8a9c98f

WORKDIR /app
COPY generate.py library.json /app/
# Readable for any user id, whatever the file modes of the checkout were.
RUN useradd -m -u 10001 entrant && chmod 0755 /app && chmod 0644 /app/*

ENV PYTHONDONTWRITEBYTECODE=1
USER entrant
ENTRYPOINT ["python", "/app/generate.py"]
