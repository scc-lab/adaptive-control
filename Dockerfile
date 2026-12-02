FROM ubuntu:24.04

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
    
# Install system dependencies, Poppler, and TeX Live (LuaLaTeX, TikZ, mathtools, fonts)
RUN apt-get install -y --no-install-recommends \
    ca-certificates \
    git \
    python3 \
    python3-pip \
    python3-venv \
    poppler-utils \
    lmodern \
    texlive-luatex \
    texlive-pictures \
    texlive-latex-recommended \
    texlive-latex-extra \
    texlive-fonts-recommended \
    texlive-science \
    && update-ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# Create a virtual environment and install Jupyter
RUN python3 -m venv /opt/venv
ENV PATH="/opt/venv/bin:$PATH"
RUN pip install --no-cache-dir jupyter
