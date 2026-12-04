#!/usr/bin/env bash
#
# x2-dev.sh — build, start and log into the AgiBot X2 AimDK development container.
#
# The X2 SDK's prebuilt MuJoCo simulator needs ROS 2 Humble, which the host
# (Ubuntu 24.04) cannot provide; this wrapper runs it in a matching 22.04 image
# with X11 and (optionally) GPU access forwarded, and drops you into a shell.
#
#   ./x2-dev.sh                 # ensure the container runs, then log in
#   ./x2-dev.sh run 'ros2 topic list'   # run one command inside
#   ./x2-dev.sh rebuild         # rebuild image from scratch and recreate container
#   ./x2-dev.sh help
#
set -euo pipefail

# Docker's socket belongs to the `docker` group, and a login session can predate your membership
# in it (then `docker` fails with "permission denied ... /var/run/docker.sock" even though
# `getent group docker` lists you). If this shell cannot reach the daemon but `sg docker` can,
# re-run this script inside the docker group. X2_DOCKER_REEXEC stops the re-run from looping.
if [ -z "${X2_DOCKER_REEXEC:-}" ] && ! docker info >/dev/null 2>&1 && sg docker -c true >/dev/null 2>&1; then
  export X2_DOCKER_REEXEC=1
  exec sg docker -c "$(printf '%q ' "$0" "$@")"
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DOCKER="${DOCKER:-docker}"
IMAGE="${X2_IMAGE:-x2-humble:latest}"
CONTAINER="${X2_CONTAINER:-x2-humble}"
CONTAINER_USER="${X2_USER:-dev}"
HOST_MOUNT="${X2_HOST_MOUNT:-$HOME/projects}"
MOUNT_AT="/work"
LOGIN_WORKDIR="${MOUNT_AT}/x2_docker"

USE_GPU=auto       # auto | yes | no
USE_X11=yes
NO_CACHE=""
COMMAND="login"
RUN_ARGS=()

# Proxy handling. The Docker daemon is a systemd service and build containers are
# separate network namespaces, so the invoking shell's proxy variables never reach
# them; we forward the proxy explicitly where it is needed.
PROXY_MODE="${X2_PROXY_MODE:-auto}"                            # auto | on | off
PROXY="${X2_PROXY:-${http_proxy:-${HTTP_PROXY:-}}}"           # e.g. http://127.0.0.1:7890
UBUNTU_MIRROR="${X2_UBUNTU_MIRROR:-}"                          # build-arg override
ROS_MIRROR="${X2_ROS_MIRROR:-}"                                # build-arg override

usage() {
  cat <<EOF
Usage: $(basename "$0") [command] [options]

Commands:
  login        (default) ensure the container is running and open a shell in it
  root         open a shell in the container as root
  run CMD...   run CMD inside the container and exit with its status
               e.g.  $(basename "$0") run 'ros2 topic list'
  build        build the image
  rebuild      build the image with --no-cache and recreate the container
  start        start the container if it exists (no shell)
  stop         stop the container
  restart      restart the container
  status       show image and container state
  logs         show container logs
  rm           stop and remove the container (the image is kept)
  proxy-setup [URL]  configure the Docker *daemon* to use a proxy (needs sudo)
  proxy-off          remove that daemon proxy configuration (needs sudo)
  help         this message

Options:
  --no-gpu           don't request GPU access (software GL rendering)
  --gpu              require GPU access (fail if unavailable)
  --no-x11           don't forward X11 (no MuJoCo viewer)
  --mount DIR        host directory to mount at ${MOUNT_AT} (default: \$HOME/projects)
  --image NAME       image name (default: ${IMAGE})
  --container NAME   container name (default: ${CONTAINER})
  --no-cache         pass --no-cache to docker build
  --proxy URL        proxy for builds/containers (default: \$http_proxy if set)
  --no-proxy         never use a proxy for builds or containers
  --ubuntu-mirror U  apt mirror for the Ubuntu base layer (default: TUNA)
  --ros-mirror URL   apt mirror for the ROS 2 packages (default: TUNA)

Notes:
  * First run builds the image (Ubuntu 22.04, ROS 2 Humble, onnxruntime); expect a
    few minutes and ~2-3 GB. The image uses the TUNA mirrors by default because
    packages.ros.org measured 0.02 MiB/s from this host vs 2 MiB/s for TUNA, so no
    proxy is needed for the build.
  * Image *pulls* are done by the docker daemon, which never inherits your shell's
    proxy variables. If pulls are slow or blocked, run:
        $(basename "$0") proxy-setup http://127.0.0.1:7890
  * '--mount' is where your host projects appear inside the container, so the X2 SDK at
    ~/projects/x2_references/aimdk-aarch64-artifacts is ${MOUNT_AT}/x2_references/aimdk-aarch64-artifacts.
EOF
}

info()  { printf '\033[1;32m[x2-dev]\033[0m %s\n' "$*"; }
warn()  { printf '\033[1;33m[x2-dev]\033[0m %s\n' "$*" >&2; }
die()   { printf '\033[1;31m[x2-dev] error:\033[0m %s\n' "$*" >&2; exit 1; }
run_q() { "$DOCKER" "$@" >/dev/null 2>&1; }

proxy_enabled() { [ "$PROXY_MODE" != "off" ] && [ -n "$PROXY" ]; }

build_proxy_args=()
set_build_proxy_args() {
  build_proxy_args=()
  proxy_enabled || return 0
  build_proxy_args=(--build-arg "HTTP_PROXY=$PROXY" --build-arg "HTTPS_PROXY=$PROXY"
                    --build-arg "http_proxy=$PROXY" --build-arg "https_proxy=$PROXY"
                    --build-arg "NO_PROXY=localhost,127.0.0.1,::1"
                    --build-arg "no_proxy=localhost,127.0.0.1,::1")
}

exec_proxy_args=()
set_exec_proxy_args() {
  exec_proxy_args=()
  proxy_enabled || return 0
  exec_proxy_args=(-e "HTTP_PROXY=$PROXY" -e "HTTPS_PROXY=$PROXY"
                   -e "http_proxy=$PROXY" -e "https_proxy=$PROXY"
                   -e "NO_PROXY=localhost,127.0.0.1,::1" -e "no_proxy=localhost,127.0.0.1,::1")
}

require_docker() {
  command -v "$DOCKER" >/dev/null 2>&1 || die "docker not found on PATH.
  Install it first, e.g.:
      sudo apt update && sudo apt install -y docker.io docker-compose-v2
      sudo systemctl enable --now docker
      sudo usermod -aG docker \$USER && newgrp docker"
  "$DOCKER" info >/dev/null 2>&1 || die "cannot talk to the Docker daemon.
  Check that it is running and that you are in the 'docker' group:
      sudo systemctl start docker
      sudo usermod -aG docker \$USER && newgrp docker
      docker run --rm hello-world"
}

image_exists()     { run_q image inspect "$IMAGE"; }
container_exists() { run_q container inspect "$CONTAINER"; }
container_running() {
  [ "$("$DOCKER" inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" = "true" ]
}

gpu_available() {
  "$DOCKER" info --format '{{json .Runtimes}}' 2>/dev/null | grep -q '"nvidia"'
}

build_image() {
  local net_args=() extra=()

  set_build_proxy_args
  if [ "${#build_proxy_args[@]}" -gt 0 ]; then
    extra+=("${build_proxy_args[@]}")
    case "$PROXY" in
      *127.0.0.1*|*localhost*)
        # A loopback proxy lives in the host network namespace; build containers
        # have their own, so they must share the host's to reach it.
        net_args=(--network=host)
        info "forwarding proxy $PROXY into the build (with --network=host)" ;;
      *) info "forwarding proxy $PROXY into the build" ;;
    esac
  fi
  if [ -n "$UBUNTU_MIRROR" ]; then extra+=(--build-arg "UBUNTU_MIRROR=$UBUNTU_MIRROR"); fi
  if [ -n "$ROS_MIRROR" ]; then extra+=(--build-arg "ROS_APT_MIRROR=$ROS_MIRROR"); fi

  info "building image $IMAGE from $SCRIPT_DIR/Dockerfile"
  "$DOCKER" build \
    --build-arg "USER_UID=$(id -u)" \
    --build-arg "USER_GID=$(id -g)" \
    --build-arg "USERNAME=${CONTAINER_USER}" \
    "${net_args[@]}" "${extra[@]}" \
    ${NO_CACHE:+--no-cache} \
    -t "$IMAGE" "$SCRIPT_DIR"
  info "image built: $IMAGE"
}

x11_args=()
setup_x11() {
  [ "$USE_X11" = "yes" ] || return 0
  if [ -z "${DISPLAY:-}" ]; then
    warn "DISPLAY is unset — the MuJoCo viewer will not be able to open a window"
    return 0
  fi
  if ! command -v xhost >/dev/null 2>&1; then
    warn "xhost not found (sudo apt install -y x11-xserver-utils) — no X11 forwarding"
    return 0
  fi
  if ! xhost +local:docker >/dev/null 2>&1; then
    warn "xhost +local:docker failed — no X11 forwarding"
    return 0
  fi
  info "granted X11 access to local containers (revoke later with: xhost -local:docker)"
  x11_args=(-e "DISPLAY=${DISPLAY}" -v /tmp/.X11-unix:/tmp/.X11-unix)
}

gpu_args=()
setup_gpu() {
  case "$USE_GPU" in
    no)   return 0 ;;
    yes)  gpu_available || die "--gpu requested but the NVIDIA container runtime is not configured.
  Install the toolkit and restart docker:
      sudo apt install -y nvidia-container-toolkit
      sudo nvidia-ctk runtime configure --runtime=docker
      sudo systemctl restart docker" ;;
    auto) gpu_available || { warn "NVIDIA container runtime not found — continuing without GPU (software rendering)"; return 0; } ;;
  esac
  gpu_args=(--gpus all \
            -e NVIDIA_DRIVER_CAPABILITIES=all \
            -e __NV_PRIME_RENDER_OFFLOAD=1 \
            -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
            -e QT_X11_NO_MITSHM=1)
  info "GPU access enabled"
}

create_container() {
  [ -d "$HOST_MOUNT" ] || die "host mount '$HOST_MOUNT' does not exist"
  local dev_args=()
  [ -e /dev/dri ] && dev_args=(--device=/dev/dri)

  info "creating container $CONTAINER (mount ${HOST_MOUNT} -> ${MOUNT_AT})"
  # --init runs tini as PID 1 so orphaned children get reaped. Without it, PID 1 is
  # `sleep infinity`, killed processes stay in the table as zombies forever, and the
  # simulator's vendor launcher (pgrep -f start_sim.sh) then refuses to ever start again.
  "$DOCKER" run -d \
    --name "$CONTAINER" \
    --init \
    --hostname "$CONTAINER" \
    --add-host "${CONTAINER}:127.0.0.1" \
    --net=host \
    --ipc=host \
    "${gpu_args[@]}" \
    "${x11_args[@]}" \
    "${dev_args[@]}" \
    -v "${HOST_MOUNT}:${MOUNT_AT}" \
    "$IMAGE" sleep infinity
  info "container created and running"
}

ensure_container() {
  if ! image_exists; then
    info "image $IMAGE not found"
    build_image
  fi
  if ! container_exists; then
    create_container
  elif ! container_running; then
    info "starting existing container $CONTAINER"
    "$DOCKER" start "$CONTAINER" >/dev/null
  fi
}

login() {
  setup_x11; setup_gpu
  ensure_container
  set_exec_proxy_args
  banner
  exec "$DOCKER" exec -it --user "$CONTAINER_USER" --workdir "$LOGIN_WORKDIR" \
    "${exec_proxy_args[@]}" "$CONTAINER" bash -l
}

banner() {
  cat <<EOF

  X2 AimDK container '${CONTAINER}' is running (ROS 2 Humble).
    host projects : ${HOST_MOUNT}  ->  ${MOUNT_AT}
    login dir     : ${LOGIN_WORKDIR}
    X2 SDK        : ${MOUNT_AT}/x2_references/aimdk-aarch64-artifacts
    sim launcher  : cd ${MOUNT_AT}/x2_references/aimdk-aarch64-artifacts/extra/x2_rl_deploy/x2_rl_deploy_mujoco/bin && ./start_sim.sh -s
    controller    : cd <a colcon workspace> && colcon build  (sources: .../extra/x2_rl_deploy)
    RMW_IMPLEMENTATION is preset to rmw_cyclonedds_cpp (matches start_sim.sh)
    exit          : Ctrl-D / 'exit'

EOF
}

cmd_run() {
  [ "${#RUN_ARGS[@]}" -gt 0 ] || die "run needs a command, e.g.: $(basename "$0") run 'ros2 topic list'"
  setup_x11; setup_gpu
  ensure_container
  set_exec_proxy_args
  # Pass the command as one argument to a login shell. (printf %q escaping here
  # produced a string the container's bash treated as a single filename.)
  "$DOCKER" exec --user "$CONTAINER_USER" --workdir "$LOGIN_WORKDIR" "${exec_proxy_args[@]}" "$CONTAINER" \
    bash -lc "${RUN_ARGS[*]}"
}

cmd_root() {
  setup_x11; setup_gpu
  ensure_container
  exec "$DOCKER" exec -it --user root --workdir "$LOGIN_WORKDIR" "$CONTAINER" bash -l
}

cmd_proxy_setup() {
  local url="${1:-$PROXY}"
  [ -n "$url" ] || die "no proxy given; use: $(basename "$0") proxy-setup http://127.0.0.1:7890"
  info "configuring the Docker daemon to use $url (sudo required)"
  container_running && warn "restarting the daemon will stop container $CONTAINER; run '$(basename "$0") login' afterwards"
  sudo mkdir -p /etc/systemd/system/docker.service.d
  sudo tee /etc/systemd/system/docker.service.d/proxy.conf >/dev/null <<EOF
[Service]
Environment="HTTP_PROXY=${url}"
Environment="HTTPS_PROXY=${url}"
Environment="http_proxy=${url}"
Environment="https_proxy=${url}"
Environment="NO_PROXY=localhost,127.0.0.1,::1"
Environment="no_proxy=localhost,127.0.0.1,::1"
EOF
  sudo systemctl daemon-reload
  sudo systemctl restart docker
  info "daemon restarted"
  sleep 2
  "$DOCKER" info 2>/dev/null | grep -i -E 'proxy' | sed 's/^/  /' || \
    warn "could not read the daemon proxy settings (is it up?)"
}

cmd_proxy_off() {
  info "removing the daemon proxy configuration (sudo required)"
  sudo rm -f /etc/systemd/system/docker.service.d/proxy.conf
  sudo rmdir /etc/systemd/system/docker.service.d 2>/dev/null || true
  sudo systemctl daemon-reload
  sudo systemctl restart docker
  info "daemon restarted without a proxy"
}

while [ "$#" -gt 0 ]; do
  case "$1" in
    login|shell|start|stop|restart|status|logs|rm|build|rebuild|root|help|-h|--help)
      COMMAND="$1"; shift ;;
    proxy-setup|proxy-off)
      COMMAND="$1"; shift
      if [ "$COMMAND" = "proxy-setup" ] && [ "$#" -gt 0 ] && [ "${1#-}" = "$1" ]; then
        PROXY="$1"; PROXY_MODE=on; shift
      fi ;;
    run)
      COMMAND="run"; shift
      RUN_ARGS=("$@"); break ;;
    --no-gpu)   USE_GPU=no;   shift ;;
    --gpu)      USE_GPU=yes;  shift ;;
    --no-x11)   USE_X11=no;   shift ;;
    --no-cache) NO_CACHE="1"; shift ;;
    --proxy)    PROXY_MODE=on; PROXY="${2:?--proxy needs a URL}"; shift 2 ;;
    --no-proxy) PROXY_MODE=off; shift ;;
    --ubuntu-mirror) UBUNTU_MIRROR="${2:?--ubuntu-mirror needs a URL}"; shift 2 ;;
    --ros-mirror)    ROS_MIRROR="${2:?--ros-mirror needs a URL}"; shift 2 ;;
    --mount)    HOST_MOUNT="${2:?--mount needs a directory}"; shift 2 ;;
    --image)    IMAGE="${2:?--image needs a name}"; shift 2 ;;
    --container) CONTAINER="${2:?--container needs a name}"; shift 2 ;;
    *) die "unknown argument '$1' (try: $(basename "$0") help)" ;;
  esac
done

case "$COMMAND" in
  help|-h|--help) usage; exit 0 ;;
  login|shell)    require_docker; login ;;
  root)           require_docker; cmd_root ;;
  run)            require_docker; cmd_run ;;
  build)          require_docker; build_image ;;
  rebuild)
    require_docker
    NO_CACHE="1"
    container_exists && { info "removing container $CONTAINER"; run_q rm -f "$CONTAINER" || true; }
    build_image
    setup_x11; setup_gpu
    create_container
    ;;
  start)
    require_docker
    container_exists || die "container $CONTAINER does not exist (run: $(basename "$0") login)"
    "$DOCKER" start "$CONTAINER" >/dev/null && info "started $CONTAINER" ;;
  stop)
    require_docker
    container_exists || die "container $CONTAINER does not exist"
    "$DOCKER" stop "$CONTAINER" >/dev/null && info "stopped $CONTAINER" ;;
  restart)
    require_docker
    container_exists || die "container $CONTAINER does not exist"
    "$DOCKER" restart "$CONTAINER" >/dev/null && info "restarted $CONTAINER" ;;
  status)
    require_docker
    printf 'image     : %s %s\n' "$IMAGE" \
      "$(image_exists && echo present || echo MISSING)"
    if container_exists; then
      printf 'container : %s %s\n' "$CONTAINER" \
        "$(container_running && echo running || echo stopped)"
      "$DOCKER" inspect -f '  started: {{.State.StartedAt}}
  id:      {{.Id}}' "$CONTAINER"
      printf '  gpus:    %s\n' "$(gpu_available && echo 'nvidia runtime available' || echo 'none')"
    else
      printf 'container : %s MISSING\n' "$CONTAINER"
    fi
    printf 'ros distro needed inside: humble (ubuntu 22.04)\n' ;;
  logs)
    require_docker
    container_exists || die "container $CONTAINER does not exist"
    "$DOCKER" logs --tail 50 "$CONTAINER" ;;
  rm)
    require_docker
    container_exists || die "container $CONTAINER does not exist"
    "$DOCKER" rm -f "$CONTAINER" >/dev/null && info "removed container $CONTAINER" ;;
  proxy-setup) require_docker; cmd_proxy_setup ;;
  proxy-off)   require_docker; cmd_proxy_off ;;
  *) usage; exit 1 ;;
esac
