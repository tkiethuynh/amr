FROM python:3.12-slim-bookworm

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    HOME=/tmp \
    LIBGL_ALWAYS_SOFTWARE=1 \
    MESA_GL_VERSION_OVERRIDE=3.3

RUN apt-get update && apt-get install -y --no-install-recommends \
    xvfb \
    xauth \
    libgl1 \
    libglx-mesa0 \
    libegl1 \
    libxrender1 \
    libxcursor1 \
    libxinerama1 \
    libxi6 \
    libxext6 \
    libx11-6 \
    libxt6 \
    libfontconfig1 \
    libfreetype6 \
    libgomp1 \
    fonts-dejavu-core \
    && rm -rf /var/lib/apt/lists/*

RUN pip install --no-cache-dir --upgrade pip && \
    pip install --no-cache-dir build123d-mcp

WORKDIR /home/ubuntu/ws/amr

ENTRYPOINT ["build123d-mcp"]
