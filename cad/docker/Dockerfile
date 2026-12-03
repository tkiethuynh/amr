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

# Pinned to the versions claimed in cad/README.md (verified to resolve on
# linux/arm64: these are the versions installed in the existing
# amr-build123d-mcp image).
RUN pip install --no-cache-dir --upgrade pip && \
    pip install --no-cache-dir \
        "build123d==0.13.0" \
        "build123d-mcp==0.3.91" \
        "cadquery-ocp-novtk==8.0.1.1.0" \
        "vtk==9.7.2" \
        "resvg-py==0.5.0" \
        "networkx==3.7" \
        "lxml==6.2.1"

WORKDIR /home/ubuntu/ws/amr

ENTRYPOINT ["build123d-mcp"]
