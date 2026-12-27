FROM python:3.11.18-slim@sha256:ffe4b0c76963e64f05484d74dbb3f67fad1effcf3c5c22c2235f0fafc8a9c98f
WORKDIR /app
COPY generate.py /app/generate.py
COPY hills.json /app/hills.json
USER 10001:10001
ENTRYPOINT ["python", "-I", "-B", "/app/generate.py"]
