FROM texlive/texlive:latest-medium

ENV DEBIAN_FRONTEND=noninteractive

# Install curl
RUN apt-get update && apt-get install -y curl

# Install Quarto CLI
ARG GH=https://github.com
ARG REPO=quarto-dev/quarto-cli
ARG VER=1.11.9
RUN curl -fLO "${GH}/${REPO}/releases/download/v${VER}/quarto-${VER}-linux-amd64.deb" \
    && dpkg -i "quarto-${VER}-linux-amd64.deb" \
    && rm "quarto-${VER}-linux-amd64.deb"
    
# Install system tools, Poppler, and Python
RUN apt-get update && apt-get install -y --no-install-recommends \
    curl \
    ca-certificates \
    git \
    python3 \
    python3-pip \
    python3-venv \
    poppler-utils \
    && update-ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# Ensure tlmgr is up to date and install any extra packages needed for TikZ/LuaLaTeX
RUN tlmgr update --self \
    && tlmgr install standalone pgf mathtools amsmath lmodern

# Create a virtual environment and install Jupyter
RUN python3 -m venv /opt/venv
ENV PATH="/opt/venv/bin:$PATH"
RUN pip install --no-cache-dir jupyter
