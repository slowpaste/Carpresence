# Teleplisence internet relay. Build from the repo root so the cockpit (public/) is included:
#   docker build -f relay/Dockerfile -t teleplisence-relay .
FROM python:3.12-slim
WORKDIR /app
COPY relay/relay.py /app/relay.py
COPY public /app/public
ENV RELAY_PUBLIC=/app/public RELAY_DATA=/data RELAY_PORT=8080 PYTHONUNBUFFERED=1
RUN useradd -r -u 10001 relay && mkdir -p /data && chown relay /data
USER relay
VOLUME /data
EXPOSE 8080
HEALTHCHECK --interval=30s --timeout=3s CMD python -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:8080/healthz')"
CMD ["python", "/app/relay.py", "serve"]
