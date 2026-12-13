(function (Scratch) {
  "use strict";

  // ---------- Einstellungen ----------
  const ROS_URL = "ws://127.0.0.1:9090";
  const RECONNECT_MS = 2000;               // neuer Verbindungsversuch alle 2 s
  const COMMAND_TOPIC = "/robot/command";
  const STATUS_TOPIC = "/morobot/status";

  // ---------- WebSocket mit automatischem Neuverbinden ----------
  class ROSSocket {
    constructor(url, onOpen, onMessage) {
      this.url = url;
      this.onOpen = onOpen;
      this.onMessage = onMessage;
      this.socket = null;
      this.timer = null;
      this.wasOpen = false;
    }

    start() {
      this.connect();
    }

    connect() {
      let socket;
      try {
        socket = new WebSocket(this.url);
      } catch (error) {
        console.error("[robot] WebSocket-Fehler:", error);
        this.scheduleReconnect();
        return;
      }
      this.socket = socket;

      socket.addEventListener("open", () => {
        this.wasOpen = true;
        console.log("[robot] Verbunden mit " + this.url);
        this.onOpen();
      });

      // Nach einem Fehler kommt immer auch "close", dort wird neu verbunden.
      socket.addEventListener("error", () => {});

      socket.addEventListener("close", () => {
        if (this.socket !== socket) return;
        this.socket = null;
        if (this.wasOpen) {
          console.log("[robot] Verbindung getrennt, versuche neu zu verbinden ...");
          this.wasOpen = false;
        }
        this.scheduleReconnect();
      });

      socket.addEventListener("message", (event) => {
        try {
          this.onMessage(JSON.parse(event.data));
        } catch (error) {
          console.error("[robot] Ungueltiges JSON:", error);
        }
      });
    }

    scheduleReconnect() {
      if (this.timer) return;
      this.timer = setTimeout(() => {
        this.timer = null;
        this.connect();
      }, RECONNECT_MS);
    }

    isConnected() {
      return !!this.socket && this.socket.readyState === WebSocket.OPEN;
    }

    send(obj) {
      if (!this.isConnected()) return false;
      this.socket.send(JSON.stringify(obj));
      return true;
    }
  }

  // ---------- ROS-Nachrichten ----------
  class ROSComms {
    constructor(url) {
      this.status = "nicht verbunden";
      this.socket = new ROSSocket(
        url,
        () => this.onConnected(),
        (msg) => this.onMessage(msg)
      );
    }

    start() {
      this.socket.start();
    }

    onConnected() {
      // Nach jedem (Neu-)Verbinden wieder abonnieren
      this.socket.send({
        op: "subscribe",
        topic: STATUS_TOPIC,
        type: "std_msgs/msg/String"
      });
    }

    onMessage(msg) {
      if (msg.op === "publish" && msg.topic === STATUS_TOPIC && msg.msg) {
        this.status = String(msg.msg.data);
      }
    }

    isConnected() {
      return this.socket.isConnected();
    }

    // axis: "1" und "2" = Drehgelenke (Grad), "3" = Linearachse (mm)
    sendCommand(payload) {
      const ok = this.socket.send({
        op: "publish",
        topic: COMMAND_TOPIC,
        type: "std_msgs/msg/String",
        msg: { data: JSON.stringify(payload) }
      });
      if (!ok) {
        console.warn("[robot] Nicht verbunden, Befehl verworfen");
      }
    }

    // relativ: um value weiter
    moveAxis(axis, value) {
      this.sendCommand({ command: "move_axis", axis: axis, distance: value });
    }

    // absolut: auf value setzen
    setAxis(axis, value) {
      this.sendCommand({ command: "set_axis", axis: axis, value: value });
    }
  }

  // ---------- Scratch-Extension ----------
  class RobotExtension {
    constructor(ros) {
      this.ros = ros;
    }

    getInfo() {
      return {
        id: "robot",
        name: "RobotControl",
        blocks: [
          {
            opcode: "rotateJoint",
            blockType: Scratch.BlockType.COMMAND,
            text: "Drehe Gelenk [JOINT] um [ANGLE] Grad",
            arguments: {
              JOINT: { type: Scratch.ArgumentType.STRING, menu: "joints", defaultValue: "1" },
              ANGLE: { type: Scratch.ArgumentType.NUMBER, defaultValue: 10 }
            }
          },
          {
            opcode: "moveLinear",
            blockType: Scratch.BlockType.COMMAND,
            text: "Bewege Linearachse um [DISTANCE] mm",
            arguments: {
              DISTANCE: { type: Scratch.ArgumentType.NUMBER, defaultValue: 5 }
            }
          },
          {
            opcode: "setJoint",
            blockType: Scratch.BlockType.COMMAND,
            text: "Setze Gelenk [JOINT] auf [ANGLE] Grad",
            arguments: {
              JOINT: { type: Scratch.ArgumentType.STRING, menu: "joints", defaultValue: "1" },
              ANGLE: { type: Scratch.ArgumentType.NUMBER, defaultValue: 0 }
            }
          },
          {
            opcode: "setLinear",
            blockType: Scratch.BlockType.COMMAND,
            text: "Setze Linearachse auf [POSITION] mm",
            arguments: {
              POSITION: { type: Scratch.ArgumentType.NUMBER, defaultValue: 0 }
            }
          },
          "---",
          {
            opcode: "isConnected",
            blockType: Scratch.BlockType.BOOLEAN,
            text: "ROS verbunden?"
          },
          {
            opcode: "robotStatus",
            blockType: Scratch.BlockType.REPORTER,
            text: "Roboter-Status"
          }
        ],
        menus: {
          joints: {
            acceptReporters: false,
            items: ["1", "2"]
          }
        }
      };
    }

    rotateJoint(args) {
      const joint = String(args.JOINT);
      const angle = Number(args.ANGLE);
      if (joint !== "1" && joint !== "2") return;
      if (!Number.isFinite(angle)) return;
      this.ros.moveAxis(joint, angle);
    }

    moveLinear(args) {
      const distance = Number(args.DISTANCE);
      if (!Number.isFinite(distance)) return;
      this.ros.moveAxis("3", distance);
    }

    setJoint(args) {
      const joint = String(args.JOINT);
      const angle = Number(args.ANGLE);
      if (joint !== "1" && joint !== "2") return;
      if (!Number.isFinite(angle)) return;
      this.ros.setAxis(joint, angle);
    }

    setLinear(args) {
      const position = Number(args.POSITION);
      if (!Number.isFinite(position)) return;
      this.ros.setAxis("3", position);
    }

    isConnected() {
      return this.ros.isConnected();
    }

    robotStatus() {
      return this.ros.isConnected() ? this.ros.status : "nicht verbunden";
    }
  }

  // Erst registrieren, dann verbinden: Die Bloecke erscheinen auch ohne ROS.
  const ros = new ROSComms(ROS_URL);
  Scratch.extensions.register(new RobotExtension(ros));
  ros.start();
})(Scratch);
