"use strict";

const elements = {
  robotName: document.getElementById("robot-name"),
  speedScale: document.getElementById("speed-scale"),
  speedScaleValue: document.getElementById("speed-scale-value"),
  connectionDot: document.getElementById("connection-dot"),
  connectionText: document.getElementById("connection-text"),
  bridgeStatus: document.getElementById("bridge-status"),
  requestedGait: document.getElementById("requested-gait"),
  controlStatus: document.getElementById("control-status"),
  gaitButtons: document.getElementById("gait-buttons"),
  joystick: document.getElementById("joystick"),
  joystickHandle: document.getElementById("joystick-handle"),
  linearX: document.getElementById("linear-x"),
  linearY: document.getElementById("linear-y"),
  angularZ: document.getElementById("angular-z"),
  yawSlider: document.getElementById("yaw-slider"),
  zeroYaw: document.getElementById("zero-yaw"),
  enableButton: document.getElementById("enable-button"),
  stopButton: document.getElementById("stop-button"),
  messageLine: document.getElementById("message-line"),
};

const state = {
  socket: null,
  connected: false,
  enabled: false,
  pointerActive: false,

  linearX: 0.0,
  linearY: 0.0,
  angularZ: 0.0,

  limits: {
    linear_x: 0.3,
    linear_y: 0.2,
    angular_z: 0.2,
  },

  scale: 0.25,
  sentLinearX: 0.0,
  lastCommandTime: null,
  keys: new Set(),
};

function setMessage(message, isError = false) {
  elements.messageLine.textContent = message;
  elements.messageLine.classList.toggle("error", isError);
}

function setConnected(connected) {
  state.connected = connected;

  elements.connectionDot.classList.toggle("connected", connected);
  elements.connectionDot.classList.toggle("disconnected", !connected);
  elements.connectionText.textContent = connected
    ? "Connected"
    : "Disconnected";

  elements.enableButton.disabled = !connected;
  updateControlWidgets();
}

function updateControlWidgets() {
  const motionAvailable = state.connected && state.enabled;

  elements.joystick.classList.toggle("disabled", !motionAvailable);
  elements.yawSlider.disabled = !motionAvailable;
  elements.zeroYaw.disabled = !motionAvailable;

  document.querySelectorAll(".gait-button").forEach((button) => {
    const isStance = button.dataset.gait === "stance";
    button.disabled = !state.connected || (!state.enabled && !isStance);
  });
}

function setEnabled(enabled) {
  state.enabled = enabled;
  elements.controlStatus.textContent = enabled ? "ENABLED" : "STOPPED";

  if (!enabled) {
    resetMotion();
  }

  updateControlWidgets();
}

function send(message) {
  if (
    state.socket !== null &&
    state.socket.readyState === WebSocket.OPEN
  ) {
    state.socket.send(JSON.stringify(message));
    return true;
  }

  return false;
}

function renderGaits(gaits) {
  elements.gaitButtons.replaceChildren();

  for (const gait of gaits) {
    const button = document.createElement("button");
    button.className = "gait-button";
    button.dataset.gait = gait;
    button.textContent = gait.replaceAll("_", " ").toUpperCase();

    button.addEventListener("click", () => {
      send({
        type: "gait",
        name: gait,
      });

      elements.requestedGait.textContent = gait;

      document.querySelectorAll(".gait-button").forEach((item) => {
        item.classList.toggle("selected", item === button);
      });
    });

    elements.gaitButtons.appendChild(button);
  }

  updateControlWidgets();
}

function processServerMessage(message) {
  switch (message.type) {
    case "configuration":
      elements.robotName.textContent = `Robot: ${message.robot_name}`;
      elements.bridgeStatus.textContent = message.bridge_status;

      state.limits = message.limits;
      renderGaits(message.available_gaits);
      break;

    case "gaits":
      renderGaits(message.values);
      break;

    case "status":
      elements.bridgeStatus.textContent = message.value;
      if (message.value.startsWith("GAIT_REQUESTED:")) {
        const gait = message.value.slice("GAIT_REQUESTED:".length);
        elements.requestedGait.textContent = gait;
        document.querySelectorAll(".gait-button").forEach((button) => {
          button.classList.toggle("selected", button.dataset.gait === gait);
        });
      }

      if (message.value.startsWith("STOPPED")) {
        setEnabled(false);
      }

      if (message.value.startsWith("ERROR")) {
        setMessage(message.value, true);
      } else {
        setMessage(message.value);
      }
      break;

    case "control_state":
      if (message.state === "enabled") {
        setEnabled(true);
        setMessage("Control enabled");
      } else {
        setEnabled(false);
        setMessage(`Stopped: ${message.reason ?? "unknown"}`);
      }
      break;

    case "error":
      setMessage(message.message, true);
      break;

    default:
      console.warn("Unknown server message", message);
  }
}

function connect() {
  const protocol = window.location.protocol === "https:" ? "wss:" : "ws:";
  const socketUrl = `${protocol}//${window.location.host}/ws`;

  state.socket = new WebSocket(socketUrl);

  state.socket.addEventListener("open", () => {
    setConnected(true);
    setMessage("Connected to robot control server");
  });

  state.socket.addEventListener("message", (event) => {
    try {
      processServerMessage(JSON.parse(event.data));
    } catch (error) {
      setMessage(`Invalid server response: ${error}`, true);
    }
  });

  state.socket.addEventListener("close", () => {
    setConnected(false);
    setEnabled(false);
    setMessage("Connection lost. Robot command stopped.", true);

    window.setTimeout(connect, 1500);
  });

  state.socket.addEventListener("error", () => {
    state.socket.close();
  });
}

function updateVelocityDisplay() {
  elements.linearX.textContent = `${state.linearX.toFixed(3)} m/s`;
  elements.linearY.textContent = `${state.linearY.toFixed(3)} m/s`;
  elements.angularZ.textContent = `${state.angularZ.toFixed(3)} rad/s`;
}

function centerJoystick() {
  elements.joystickHandle.style.left = "50%";
  elements.joystickHandle.style.top = "50%";
}

function resetMotion(preserveCommand = false) {
  state.linearX = 0.0;
  state.linearY = 0.0;
  state.angularZ = 0.0;

  state.keys.clear();
  if (!preserveCommand) {
    state.sentLinearX = 0.0;
    state.lastCommandTime = null;
  }
  elements.yawSlider.value = "0";

  centerJoystick();
  updateVelocityDisplay();
}

function updateJoystick(event) {
  const bounds = elements.joystick.getBoundingClientRect();

  const centerX = bounds.left + bounds.width / 2;
  const centerY = bounds.top + bounds.height / 2;
  const radius = bounds.width * 0.38;

  let dx = event.clientX - centerX;
  let dy = event.clientY - centerY;

  const distance = Math.hypot(dx, dy);

  if (distance > radius) {
    dx = (dx / distance) * radius;
    dy = (dy / distance) * radius;
  }

  const normalizedX = dx / radius;
  const normalizedY = dy / radius;

  state.linearX = -normalizedY * state.limits.linear_x * state.scale;
  state.linearY = -normalizedX * state.limits.linear_y * state.scale;

  elements.joystickHandle.style.left =
    `${50 + (dx / bounds.width) * 100}%`;
  elements.joystickHandle.style.top =
    `${50 + (dy / bounds.height) * 100}%`;

  updateVelocityDisplay();
}

elements.speedScale.addEventListener("input", () => {
  state.scale = Number(elements.speedScale.value) / 100;
  elements.speedScaleValue.textContent = `${elements.speedScale.value}%`;
  resetMotion(true);
});

elements.joystick.addEventListener("pointerdown", (event) => {
  if (!state.enabled) {
    return;
  }

  state.pointerActive = true;
  elements.joystick.setPointerCapture(event.pointerId);
  updateJoystick(event);
});

elements.joystick.addEventListener("pointermove", (event) => {
  if (state.pointerActive && state.enabled) {
    updateJoystick(event);
  }
});

function releaseJoystick() {
  state.pointerActive = false;
  state.linearX = 0.0;
  state.linearY = 0.0;

  centerJoystick();
  updateVelocityDisplay();
}

elements.joystick.addEventListener("pointerup", releaseJoystick);
elements.joystick.addEventListener("pointercancel", releaseJoystick);

elements.yawSlider.addEventListener("input", () => {
  const normalizedValue =
    Number(elements.yawSlider.value) / 1000.0;

  state.angularZ = normalizedValue * state.limits.angular_z * state.scale;
  updateVelocityDisplay();
});

elements.zeroYaw.addEventListener("click", () => {
  state.angularZ = 0.0;
  elements.yawSlider.value = "0";
  updateVelocityDisplay();
});

elements.enableButton.addEventListener("click", () => {
  send({type: "enable"});
});

elements.stopButton.addEventListener("click", () => {
  send({type: "stop"});
  setEnabled(false);
});

function keyboardCommand() {
  let linearX = state.linearX;
  let linearY = state.linearY;
  let angularZ = state.angularZ;

  if (state.keys.has("w")) {
    linearX = state.limits.linear_x * state.scale;
  } else if (state.keys.has("s")) {
    linearX = -state.limits.linear_x * state.scale;
  }

  if (state.keys.has("a")) {
    linearY = state.limits.linear_y * state.scale;
  } else if (state.keys.has("d")) {
    linearY = -state.limits.linear_y * state.scale;
  }

  if (state.keys.has("q")) {
    angularZ = state.limits.angular_z * state.scale;
  } else if (state.keys.has("e")) {
    angularZ = -state.limits.angular_z * state.scale;
  }

  return {linearX, linearY, angularZ};
}

window.addEventListener("keydown", (event) => {
  const key = event.key.toLowerCase();

  if (key === " ") {
    event.preventDefault();
    send({type: "stop"});
    setEnabled(false);
    return;
  }

  if (key === "enter") {
    send({type: "enable"});
    return;
  }

  if (["w", "s", "a", "d", "q", "e"].includes(key)) {
    event.preventDefault();
    state.keys.add(key);
  }
});

window.addEventListener("keyup", (event) => {
  state.keys.delete(event.key.toLowerCase());
});

document.addEventListener("visibilitychange", () => {
  if (document.hidden && state.enabled) {
    send({type: "stop"});
    setEnabled(false);
  }
});

window.setInterval(() => {
  if (!state.connected || !state.enabled) {
    return;
  }

  const command = keyboardCommand();
  const now = performance.now();
  const dt = state.lastCommandTime === null ? 0.05 : Math.min((now - state.lastCommandTime) / 1000, 0.1);
  state.lastCommandTime = now;
  const braking = Math.abs(command.linearX) < Math.abs(state.sentLinearX)
    || command.linearX * state.sentLinearX < 0;
  const rate = braking ? 0.25 : 0.4;
  const delta = Math.max(-rate * dt, Math.min(rate * dt, command.linearX - state.sentLinearX));
  state.sentLinearX += delta;
  elements.linearX.textContent = `${state.sentLinearX.toFixed(3)} m/s`;
  elements.linearY.textContent = `${command.linearY.toFixed(3)} m/s`;
  elements.angularZ.textContent = `${command.angularZ.toFixed(3)} rad/s`;

  send({
    type: "velocity",
    linear_x: state.sentLinearX,
    linear_y: command.linearY,
    angular_z: command.angularZ,
  });
}, 50);

resetMotion();
setConnected(false);
connect();