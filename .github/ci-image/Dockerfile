FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive \
    BLOOD_CC=clang-19 \
    BLOOD_HOME=/opt/blood \
    PATH="/opt/blood/bin:${PATH}"

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
      ca-certificates \
      clang-19 \
      curl \
      git \
      lld-19 \
      nodejs \
      tar \
      gzip && \
    rm -rf /var/lib/apt/lists/* && \
    curl -fsSL https://blood-lang.org/install.sh | sh -s -- --root /opt/blood && \
    blood --version && \
    clang-19 --version && \
    node --version
