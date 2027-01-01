'use strict';

// The client-only LocalVoice global: this player's voice chat. The game client sends what it knows
// ({ op: 'voiceState', enabled, tier, muted, selfMuted, deaf, transmitting, hasMicrophone, and the
// settings }) when it changes, and answers voiceDevicesAsk with voiceDevices and voiceLevelAsk with
// voiceLevel for a few seconds. The other calls go down as voiceSettings, voiceTierAsk, voiceMute,
// voiceHearSelf and voiceZones. Everything is checked here, so a bad file leaves voice working
// without effects and tells the script why.

const MODES = Object.freeze(['push', 'voice', 'open']);
const TIERS = Object.freeze(['whisper', 'normal', 'shout']);
const ROOMS = Object.freeze(['outdoors', 'hut', 'tavern', 'hall', 'church', 'dungeon']);
const MAX_ZONES = 512;
const MAX_DEVICE_NAME = 256;
const MAX_HEAR_SECONDS = 30;
const MAX_PENDING_DEVICES = 32;
const DEVICES_TIMEOUT_MILLISECONDS = 5000;
// The game client tells the level for 3 seconds after it was asked.
const LEVEL_ASK_MILLISECONDS = 1000;

function volumeUpTo(most) {
  return {
    valid: (value) => Number.isFinite(value) && value >= 0 && value <= most,
    wanted: `a number from 0 to ${most}`,
  };
}

const DEVICE = Object.freeze({
  valid: (value) => typeof value === 'string' && value.length <= MAX_DEVICE_NAME,
  wanted: "a device's name, or '' for the computer's default",
});
const SWITCH = Object.freeze({
  valid: (value) => typeof value === 'boolean',
  wanted: 'true or false',
});

// Each setting a script may read and change, and what it takes.
const SETTINGS = Object.freeze({
  mode: { valid: (value) => MODES.includes(value), wanted: "'push', 'voice' or 'open'" },
  inputDevice: DEVICE,
  outputDevice: DEVICE,
  inputVolume: volumeUpTo(4),
  outputVolume: volumeUpTo(2),
  sensitivity: volumeUpTo(1),
  echoCancellation: SWITCH,
  noiseRemoval: SWITCH,
});

function checkedSettings(changes) {
  if (changes === null || typeof changes !== 'object' || Array.isArray(changes)) {
    throw new TypeError('LocalVoice.setSettings takes an object of settings');
  }
  const checked = {};
  for (const [name, value] of Object.entries(changes)) {
    const setting = Object.hasOwn(SETTINGS, name) ? SETTINGS[name] : null;
    if (!setting) {
      throw new TypeError(`LocalVoice.setSettings: unknown setting ${name}`);
    }
    if (!setting.valid(value)) {
      throw new TypeError(`LocalVoice.setSettings: ${name} is ${setting.wanted}`);
    }
    checked[name] = value;
  }
  return checked;
}

function isPoint(value) {
  return (
    value !== null &&
    typeof value === 'object' &&
    Number.isFinite(value.x) &&
    Number.isFinite(value.y) &&
    Number.isFinite(value.z)
  );
}

// The zones as the game client takes them: eight numbers for each.
function flatZones(zones) {
  if (!Array.isArray(zones) || zones.length > MAX_ZONES) {
    throw new TypeError(`LocalVoice.setZones takes a list of at most ${MAX_ZONES} zones`);
  }
  const flat = [];
  zones.forEach((zone, index) => {
    const name = `LocalVoice.setZones: zone ${index}`;
    if (zone === null || typeof zone !== 'object' || !isPoint(zone.min) || !isPoint(zone.max)) {
      throw new TypeError(`${name} needs min and max points`);
    }
    if (zone.min.x > zone.max.x || zone.min.y > zone.max.y || zone.min.z > zone.max.z) {
      throw new RangeError(`${name}: min must not be above max`);
    }
    const room = ROOMS.indexOf(zone.reverb ?? 'outdoors');
    if (room < 0) {
      throw new TypeError(`${name}: reverb is one of ${ROOMS.join(', ')}`);
    }
    const occlusion = zone.occlusion ?? 0;
    if (!Number.isFinite(occlusion) || occlusion < 0 || occlusion > 1) {
      throw new RangeError(`${name}: occlusion is 0 to 1`);
    }
    flat.push(
      zone.min.x,
      zone.min.y,
      zone.min.z,
      zone.max.x,
      zone.max.y,
      zone.max.z,
      room,
      occlusion,
    );
  });
  return flat;
}

class ResourceLocalVoice {
  constructor({
    send,
    emit,
    now = Date.now,
    setTimer = (fn, ms) => setTimeout(fn, ms),
    clearTimer = (t) => clearTimeout(t),
  }) {
    this.send = send;
    this.emit = emit;
    this.now = now;
    this.setTimer = setTimer;
    this.clearTimer = clearTimer;
    this.state = {
      enabled: false,
      tier: 1,
      muted: false,
      deaf: false,
      transmitting: false,
      hasMicrophone: false,
    };
    this.selfMuted = false;
    this.playerMuted = false;
    this.scriptMuted = false;
    this.settings = {
      mode: 'push',
      inputDevice: '',
      outputDevice: '',
      inputVolume: 1,
      outputVolume: 1,
      sensitivity: 0.5,
      echoCancellation: false,
      noiseRemoval: true,
    };
    this.level = 0;
    this.levelAskedAt = -Infinity;
    this.levelReceivedAt = -Infinity;
    this.waitingForDevices = [];
  }

  // { op: 'voiceState', ... } from the game client.
  update(message) {
    const before = this.state.transmitting;
    this.state = {
      enabled: message.enabled === true,
      tier: Number.isInteger(message.tier) ? message.tier : 1,
      muted: message.muted === true,
      deaf: message.deaf === true,
      transmitting: message.transmitting === true,
      hasMicrophone: message.hasMicrophone === true,
    };
    for (const [name, setting] of Object.entries(SETTINGS)) {
      if (setting.valid(message[name])) {
        this.settings[name] = message[name];
      }
    }
    if (Object.hasOwn(message, 'playerMuted')) {
      this.playerMuted = message.playerMuted === true;
    }
    const nextSelfMuted = message.selfMuted === true;
    if (!nextSelfMuted) {
      this.playerMuted = false;
      this.scriptMuted = false;
    }
    this.applySelfMuted(nextSelfMuted);
    if (before !== this.state.transmitting) {
      this.emit('localVoiceTransmitting', [this.state.transmitting]);
    }
  }

  applySelfMuted(muted) {
    if (muted) {
      this.level = 0;
    }
    if (this.selfMuted !== muted) {
      this.selfMuted = muted;
      this.emit('localVoiceSelfMuted', [muted]);
    }
  }

  // { op: 'voiceLevel', level } from the game client.
  receiveLevel(message) {
    this.levelReceivedAt = this.now();
    if (this.selfMuted) {
      this.level = 0;
      return;
    }
    this.level = Number.isFinite(message.level) ? Math.max(0, Math.min(1, message.level)) : 0;
  }

  // { op: 'voiceDevices', inputs, outputs } from the game client: everyone who asked gets them.
  receiveDevices(message) {
    const names = (list) =>
      Array.isArray(list) ? list.filter((name) => typeof name === 'string') : [];
    const waiting = this.waitingForDevices;
    this.waitingForDevices = [];
    for (const entry of waiting) {
      this.clearTimer(entry.timer);
      entry.resolve({ inputs: names(message.inputs), outputs: names(message.outputs) });
    }
  }

  rejectPendingDevices(reason) {
    const waiting = this.waitingForDevices;
    this.waitingForDevices = [];
    for (const entry of waiting) {
      this.clearTimer(entry.timer);
      entry.reject(reason);
    }
  }

  // Called on entitySession changes: drop stale pending device requests and meter values without
  // wiping already-replayed native voice state (enabled, hasMicrophone, settings, mute flags).
  resetSession() {
    this.rejectPendingDevices(new Error('Resource session disconnected'));
    this.level = 0;
    this.levelAskedAt = -Infinity;
    this.levelReceivedAt = -Infinity;
  }

  disconnect() {
    this.resetSession();
    this.state = {
      enabled: false,
      tier: 1,
      muted: false,
      deaf: false,
      transmitting: false,
      hasMicrophone: false,
    };
    this.scriptMuted = false;
  }

  askForDevices() {
    if (this.waitingForDevices.length >= MAX_PENDING_DEVICES) {
      return Promise.reject(new Error('Too many pending LocalVoice.getDevices requests'));
    }
    return new Promise((resolve, reject) => {
      const entry = {
        resolve,
        reject,
        timer: null,
      };
      entry.timer = this.setTimer(() => {
        const index = this.waitingForDevices.indexOf(entry);
        if (index >= 0) {
          this.waitingForDevices.splice(index, 1);
          entry.reject(new Error('LocalVoice.getDevices timed out'));
        }
      }, DEVICES_TIMEOUT_MILLISECONDS);
      if (entry.timer && typeof entry.timer.unref === 'function') {
        entry.timer.unref();
      }
      this.waitingForDevices.push(entry);
      if (this.waitingForDevices.length === 1) {
        this.send({ op: 'voiceDevicesAsk' });
      }
    });
  }

  inputLevel() {
    if (this.selfMuted) {
      this.level = 0;
      return 0;
    }
    const now = this.now();
    if (now - this.levelAskedAt >= LEVEL_ASK_MILLISECONDS) {
      this.levelAskedAt = now;
      this.send({ op: 'voiceLevelAsk' });
    }
    // Expire based on the last response received, not the last request sent.
    if (now - this.levelReceivedAt >= 3 * LEVEL_ASK_MILLISECONDS) {
      this.level = 0;
    }
    return this.level;
  }

  changeSettings(changes) {
    const checked = checkedSettings(changes);
    if (Object.keys(checked).length === 0) {
      return;
    }
    Object.assign(this.settings, checked);
    this.send({ op: 'voiceSettings', ...checked });
  }

  facade() {
    const voice = this;
    return Object.freeze({
      isEnabled: () => voice.state.enabled,
      hasMicrophone: () => voice.state.hasMicrophone,
      isTransmitting: () => voice.state.transmitting,
      isMuted: () => voice.state.muted,
      isDeaf: () => voice.state.deaf,
      getTier: () => TIERS[voice.state.tier],
      requestTier(tier) {
        const index = TIERS.indexOf(tier);
        if (index < 0) {
          throw new TypeError("LocalVoice.requestTier: tier is 'whisper', 'normal' or 'shout'");
        }
        voice.send({ op: 'voiceTierAsk', tier: index });
      },
      getMode: () => voice.settings.mode,
      setMode(mode) {
        if (!MODES.includes(mode)) {
          throw new TypeError("LocalVoice.setMode: mode is 'push', 'voice' or 'open'");
        }
        voice.changeSettings({ mode });
      },
      getSettings: () => ({ ...voice.settings }),
      setSettings(changes) {
        voice.changeSettings(changes);
      },
      getDevices: () => voice.askForDevices(),
      getInputLevel: () => voice.inputLevel(),
      isSelfMuted: () => voice.selfMuted,
      setSelfMuted(muted) {
        if (typeof muted !== 'boolean') {
          throw new TypeError('LocalVoice.setSelfMuted takes true or false');
        }
        voice.scriptMuted = muted;
        // Post to the native runtime BEFORE emitting so reentrant listeners preserve command order.
        voice.send({ op: 'voiceMute', muted });
        if (muted) {
          voice.applySelfMuted(true);
        } else if (!voice.playerMuted) {
          voice.applySelfMuted(false);
        }
      },
      hearSelf(seconds) {
        if (!Number.isFinite(seconds) || seconds < 0 || seconds > MAX_HEAR_SECONDS) {
          throw new RangeError(`LocalVoice.hearSelf takes 0 to ${MAX_HEAR_SECONDS} seconds`);
        }
        voice.send({ op: 'voiceHearSelf', seconds });
      },
      setZones(zones) {
        voice.send({ op: 'voiceZones', zones: flatZones(zones) });
      },
    });
  }
}

module.exports = { ResourceLocalVoice, flatZones };
