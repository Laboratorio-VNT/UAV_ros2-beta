#!/bin/bash
# Sirve /camera como MJPEG por HTTP (web_video_server) más una página fullscreen
# encima, para verla desde el navegador del Quest (o cualquier dispositivo en la
# misma red). Ver docs/seguimiento-e-inspeccion.md y README.md para el contexto.
set -e

TOPIC="${1:-/camera}"
STREAM_PORT=8080
VIEWER_PORT=8081
VIEWER_DIR="/tmp/uav_camera_viewer"

echo "📦 Verificando web_video_server..."
if ! dpkg -l | grep -q ros-jazzy-web-video-server; then
    echo "   No está instalado, instalando (te va a pedir tu contraseña de sudo)..."
    sudo apt-get install -y ros-jazzy-web-video-server
fi

echo "🧹 Matando instancias previas..."
pkill -9 -f "web_video_server" 2>/dev/null || true
pkill -9 -f "http.server $VIEWER_PORT" 2>/dev/null || true

IP=$(hostname -I | awk '{print $1}')
if [ -z "$IP" ]; then
    echo "❌ No pude detectar la IP de esta máquina." >&2
    exit 1
fi
echo "🌐 IP detectada: $IP"

echo "🔥 Revisando firewall de Windows (puede pedir confirmación UAC)..."
powershell.exe -NoProfile -Command "
    \$ErrorActionPreference = 'SilentlyContinue'
    \$needed = @()
    if (-not (Get-NetFirewallRule -DisplayName 'UAV Camera Stream $STREAM_PORT' -ErrorAction SilentlyContinue)) { \$needed += 'fw$STREAM_PORT' }
    if (-not (Get-NetFirewallRule -DisplayName 'UAV Camera Viewer $VIEWER_PORT' -ErrorAction SilentlyContinue)) { \$needed += 'fw$VIEWER_PORT' }
    if (-not (Get-NetFirewallHyperVRule -Name 'UAV-Camera-Stream-$STREAM_PORT' -ErrorAction SilentlyContinue)) { \$needed += 'hv$STREAM_PORT' }
    if (-not (Get-NetFirewallHyperVRule -Name 'UAV-Camera-Viewer-$VIEWER_PORT' -ErrorAction SilentlyContinue)) { \$needed += 'hv$VIEWER_PORT' }
    if (\$needed.Count -eq 0) { Write-Host '   Ya estaban todas las reglas creadas.'; exit 0 }
    \$cmd = \"
        New-NetFirewallRule -DisplayName 'UAV Camera Stream $STREAM_PORT' -Direction Inbound -Protocol TCP -LocalPort $STREAM_PORT -Action Allow -Profile Any -ErrorAction SilentlyContinue
        New-NetFirewallRule -DisplayName 'UAV Camera Viewer $VIEWER_PORT' -Direction Inbound -Protocol TCP -LocalPort $VIEWER_PORT -Action Allow -Profile Any -ErrorAction SilentlyContinue
        New-NetFirewallHyperVRule -Name 'UAV-Camera-Stream-$STREAM_PORT' -DisplayName 'UAV Camera Stream $STREAM_PORT (WSL)' -Direction Inbound -VMCreatorId \`'{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}\`' -Protocol TCP -LocalPorts $STREAM_PORT -ErrorAction SilentlyContinue
        New-NetFirewallHyperVRule -Name 'UAV-Camera-Viewer-$VIEWER_PORT' -DisplayName 'UAV Camera Viewer $VIEWER_PORT (WSL)' -Direction Inbound -VMCreatorId \`'{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}\`' -Protocol TCP -LocalPorts $VIEWER_PORT -ErrorAction SilentlyContinue
    \"
    Start-Process powershell -Verb RunAs -ArgumentList '-NoProfile','-Command', \$cmd -Wait
    Write-Host '   Reglas creadas.'
"

echo "🎥 Levantando web_video_server en el puerto $STREAM_PORT..."
source /opt/ros/jazzy/setup.bash
nohup ros2 run web_video_server web_video_server > /tmp/web_video_server.log 2>&1 &
disown

mkdir -p "$VIEWER_DIR"
cat > "$VIEWER_DIR/index.html" <<HTML
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>UAV camera</title>
<style>
  html, body { margin: 0; padding: 0; background: #000; height: 100%; overflow: hidden; }
  img { width: 100vw; height: 100vh; object-fit: contain; display: block; }
</style>
</head>
<body>
<img src="http://$IP:$STREAM_PORT/stream?topic=$TOPIC">
</body>
</html>
HTML

echo "🖥️  Levantando visor fullscreen en el puerto $VIEWER_PORT..."
(cd "$VIEWER_DIR" && nohup python3 -m http.server $VIEWER_PORT > /tmp/camera_viewer_http.log 2>&1 & disown)

sleep 1
echo ""
echo "✅ Listo. Abrí esto en el navegador del Quest (o cualquier dispositivo en la misma red):"
echo ""
echo "   http://$IP:$VIEWER_PORT/"
echo ""
echo "   (lista completa de tópicos disponibles en http://$IP:$STREAM_PORT/)"
