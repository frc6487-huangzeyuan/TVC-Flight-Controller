export function horizontalCommand(azimuth, elevation, phase) {
  const bearing = (azimuth+phase)*Math.PI/180;
  const horizontal = Math.sin(elevation*Math.PI/180);
  return [Math.cos(bearing)*horizontal,Math.sin(bearing)*horizontal];
}

export function showGimbal(canvas, state) {
  const ctx = canvas.getContext("2d");
  const x = canvas.width/2;
  const y = canvas.height/2;
  const radius = Math.min(x,y)-30;
  ctx.clearRect(0,0,canvas.width,canvas.height);
  ctx.strokeStyle = "#52606a";
  ctx.fillStyle = "#b0c3cc";
  ctx.font = "13px Segoe UI";
  ctx.beginPath();
  ctx.moveTo(x-radius,y);
  ctx.lineTo(x+radius,y);
  ctx.moveTo(x,y-radius);
  ctx.lineTo(x,y+radius);
  ctx.stroke();
  ctx.fillText("+X",x+radius+4,y+4);
  ctx.fillText("+Y",x-8,y-radius-8);

  if (!state?.gimbal_enabled) return;
  const [azimuth,elevation] = state.gimbal_cmd_deg;
  const [horizontalX,horizontalY] = horizontalCommand(azimuth,elevation,state.gimbal_phase_deg);
  const diagramScale = radius/Math.sin(Math.PI/3);
  ctx.strokeStyle = "#5cdbcd";
  ctx.fillStyle = "#5cdbcd";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(x,y);
  ctx.lineTo(x+horizontalX*diagramScale,y-horizontalY*diagramScale);
  ctx.stroke();
  ctx.beginPath();
  ctx.arc(x+horizontalX*diagramScale,y-horizontalY*diagramScale,4,0,2*Math.PI);
  ctx.fill();
  ctx.lineWidth = 1;
}
