'use strict';

const test = require('node:test');
const assert = require('node:assert/strict');
const { ResourceLocalVoice, flatZones } = require('../../../../Client/resources/local_voice.cjs');

function rig() {
  const sent = [];
  const events = [];
  const voice = new ResourceLocalVoice({
    send: (message) => sent.push(message),
    emit: (name, args) => events.push([name, ...args]),
  });
  return { voice, api: voice.facade(), sent, events };
}

test('the state follows the game client, and a change of transmitting is told', () => {
  const { voice, api, events } = rig();
  assert.equal(api.isEnabled(), false);
  voice.update({ enabled: true, tier: 2, transmitting: true, hasMicrophone: true, mode: 'voice' });
  assert.equal(api.isEnabled(), true);
  assert.equal(api.getTier(), 'shout');
  assert.equal(api.isTransmitting(), true);
  assert.equal(api.hasMicrophone(), true);
  assert.equal(api.getMode(), 'voice');
  assert.deepEqual(events, [['localVoiceTransmitting', true]]);
  voice.update({ enabled: true, tier: 2, transmitting: true, hasMicrophone: true });
  assert.equal(events.length, 1);
});

test('asking for a tier and setting the mode go to the game client, checked', () => {
  const { api, sent } = rig();
  api.requestTier('whisper');
  api.setMode('voice');
  assert.deepEqual(sent, [
    { op: 'voiceTierAsk', tier: 0 },
    { op: 'voiceSettings', mode: 'voice' },
  ]);
  assert.throws(() => api.requestTier('loud'), TypeError);
  assert.throws(() => api.setMode('always'), TypeError);
});

test('the settings are read whole and changed in part, each checked', () => {
  const { voice, api, sent } = rig();
  voice.update({ mode: 'open', inputDevice: 'Headset', inputVolume: 2.5, noiseRemoval: false });
  assert.deepEqual(api.getSettings(), {
    mode: 'open',
    inputDevice: 'Headset',
    outputDevice: '',
    inputVolume: 2.5,
    outputVolume: 1,
    sensitivity: 0.5,
    echoCancellation: false,
    noiseRemoval: false,
  });
  api.setSettings({ outputDevice: 'Speakers', outputVolume: 0.4 });
  assert.deepEqual(sent, [{ op: 'voiceSettings', outputDevice: 'Speakers', outputVolume: 0.4 }]);
  assert.equal(api.getSettings().outputVolume, 0.4);
  assert.throws(() => api.setSettings({ inputVolume: 5 }), TypeError);
  assert.throws(() => api.setSettings({ outputVolume: NaN }), TypeError);
  assert.throws(() => api.setSettings({ noiseRemoval: 1 }), TypeError);
  assert.throws(() => api.setSettings({ constructor: 1 }), TypeError);
  assert.throws(() => api.setSettings(null), TypeError);
  // One bad setting leaves the good ones beside it unchanged too.
  assert.throws(() => api.setSettings({ outputVolume: 1, mode: 'always' }), TypeError);
  assert.equal(api.getSettings().outputVolume, 0.4);
  api.setSettings({});
  assert.equal(sent.length, 1);
});

test('the player mute is told once, whoever changed it, apart from the server mute', () => {
  const { voice, api, sent, events } = rig();
  voice.update({ enabled: true, muted: true });
  assert.equal(api.isSelfMuted(), false);
  api.setSelfMuted(true);
  voice.update({ enabled: true, selfMuted: true });
  voice.update({ enabled: true, selfMuted: false });
  assert.deepEqual(sent, [{ op: 'voiceMute', muted: true }]);
  assert.deepEqual(events, [
    ['localVoiceSelfMuted', true],
    ['localVoiceSelfMuted', false],
  ]);
  assert.throws(() => api.setSelfMuted('yes'), TypeError);
});

test('the devices are asked for once and given to everyone who waits', async () => {
  const { voice, api, sent } = rig();
  const both = Promise.all([api.getDevices(), api.getDevices()]);
  assert.deepEqual(sent, [{ op: 'voiceDevicesAsk' }]);
  voice.receiveDevices({ inputs: ['Headset', 3], outputs: ['Speakers'] });
  const expected = { inputs: ['Headset'], outputs: ['Speakers'] };
  assert.deepEqual(await both, [expected, expected]);
  api.getDevices();
  assert.equal(sent.length, 2);
});

test('the level is asked for while it is read, and an old one is not shown', () => {
  const sent = [];
  let now = 0;
  const voice = new ResourceLocalVoice({
    send: (message) => sent.push(message),
    emit: () => {},
    now: () => now,
  });
  const api = voice.facade();
  assert.equal(api.getInputLevel(), 0);
  voice.receiveLevel({ level: 0.7 });
  now = 500;
  assert.equal(api.getInputLevel(), 0.7);
  assert.equal(sent.length, 1);
  now = 1200;
  assert.equal(api.getInputLevel(), 0.7);
  assert.equal(sent.length, 2);
  now = 60000;
  assert.equal(api.getInputLevel(), 0);
});

test('hearing oneself is limited in time', () => {
  const { api, sent } = rig();
  api.hearSelf(10);
  api.hearSelf(0);
  assert.deepEqual(sent, [
    { op: 'voiceHearSelf', seconds: 10 },
    { op: 'voiceHearSelf', seconds: 0 },
  ]);
  assert.throws(() => api.hearSelf(31), RangeError);
  assert.throws(() => api.hearSelf(Infinity), RangeError);
});

test('zones are sent flat', () => {
  const min = { x: 1, y: 2, z: 3 };
  const max = { x: 4, y: 5, z: 6 };
  assert.deepEqual(
    flatZones([{ min, max, reverb: 'church', occlusion: 0.5 }]),
    [1, 2, 3, 4, 5, 6, 4, 0.5],
  );
  assert.deepEqual(flatZones([{ min, max }]), [1, 2, 3, 4, 5, 6, 0, 0]);
});

test('a bad zone is refused with a reason and nothing is sent', () => {
  const { api, sent } = rig();
  const min = { x: 1, y: 2, z: 3 };
  const max = { x: 4, y: 5, z: 6 };
  assert.throws(() => api.setZones('nope'), TypeError);
  assert.throws(() => api.setZones([{ min }]), TypeError);
  assert.throws(() => api.setZones([{ min: max, max: min }]), RangeError);
  assert.throws(() => api.setZones([{ min, max, reverb: 'cave' }]), TypeError);
  assert.throws(() => api.setZones([{ min, max, occlusion: 2 }]), RangeError);
  assert.equal(sent.length, 0);
  api.setZones([{ min, max, reverb: 'hut' }]);
  assert.equal(sent.length, 1);
});

test('reentrant localVoiceSelfMuted listener preserves native command order', () => {
  const sent = [];
  const events = [];
  const voice = new ResourceLocalVoice({
    send: (message) => sent.push(message),
    emit: (name, args) => {
      events.push([name, ...args]);
      if (name === 'localVoiceSelfMuted' && args[0] === false) {
        api.setSelfMuted(true);
      }
    },
  });
  const api = voice.facade();
  api.setSelfMuted(true);
  sent.length = 0;
  events.length = 0;
  api.setSelfMuted(false);
  assert.deepEqual(sent, [
    { op: 'voiceMute', muted: false },
    { op: 'voiceMute', muted: true },
  ]);
  assert.equal(api.isSelfMuted(), true);
});

test('script setSelfMuted(false) cannot lift a player key mute', () => {
  const { voice, api, sent, events } = rig();
  voice.update({ enabled: true, selfMuted: true, playerMuted: true });
  assert.equal(api.isSelfMuted(), true);
  events.length = 0;
  api.setSelfMuted(false);
  assert.equal(api.isSelfMuted(), true);
  assert.deepEqual(events, []);
  assert.deepEqual(sent, [{ op: 'voiceMute', muted: false }]);
});

test('getInputLevel returns 0 while self-muted and expires stale responses', () => {
  const sent = [];
  let now = 0;
  const voice = new ResourceLocalVoice({
    send: (message) => sent.push(message),
    emit: () => {},
    now: () => now,
  });
  const api = voice.facade();
  assert.equal(api.getInputLevel(), 0);
  voice.receiveLevel({ level: 0.77 });
  now = 1000;
  assert.equal(api.getInputLevel(), 0.77);
  now = 2000;
  assert.equal(api.getInputLevel(), 0.77);
  // 3 seconds after last response even though requests kept going out: expires to 0.
  now = 3000;
  assert.equal(api.getInputLevel(), 0);

  voice.receiveLevel({ level: 0.8 });
  assert.equal(api.getInputLevel(), 0.8);
  voice.update({ enabled: true, selfMuted: true, playerMuted: true });
  assert.equal(api.getInputLevel(), 0);
  voice.receiveLevel({ level: 0.9 });
  assert.equal(api.getInputLevel(), 0);
});

test('getDevices times out, caps pending requests, and rejects on disconnect', async () => {
  const timers = [];
  const voice = new ResourceLocalVoice({
    send: () => {},
    emit: () => {},
    setTimer: (fn) => {
      const id = { fn, cleared: false };
      timers.push(id);
      return id;
    },
    clearTimer: (id) => {
      if (id) id.cleared = true;
    },
  });
  const api = voice.facade();

  // Timeout clears wedge and rejects.
  const timedOut = api.getDevices();
  timers[0].fn();
  await assert.rejects(timedOut, /timed out/);

  // Cap at 32 pending requests.
  const pending = [];
  for (let i = 0; i < 32; i += 1) {
    pending.push(api.getDevices());
  }
  await assert.rejects(api.getDevices(), /Too many pending/);

  // Disconnect rejects all pending requests and clears timers.
  voice.disconnect();
  for (const promise of pending) {
    await assert.rejects(promise, /disconnected/);
  }
  assert.ok(timers.slice(1).every((t) => t.cleared));

  // New call works after disconnect.
  const after = api.getDevices();
  voice.receiveDevices({ inputs: ['Mic'], outputs: ['Out'] });
  assert.deepEqual(await after, { inputs: ['Mic'], outputs: ['Out'] });
});

test('default timer wrappers invoke unbound without binding this to ResourceLocalVoice', async () => {
  const origSetTimeout = globalThis.setTimeout;
  const origClearTimeout = globalThis.clearTimeout;
  let cleared = null;
  globalThis.setTimeout = function strictSetTimeout(fn, ms) {
    if (this !== globalThis && this !== undefined) {
      throw new TypeError('Illegal invocation');
    }
    return { fn, ms };
  };
  globalThis.clearTimeout = function strictClearTimeout(handle) {
    if (this !== globalThis && this !== undefined) {
      throw new TypeError('Illegal invocation');
    }
    cleared = handle;
  };
  try {
    const sent = [];
    const voice = new ResourceLocalVoice({
      send: (message) => sent.push(message),
      emit: () => {},
    });
    const api = voice.facade();
    const pending = api.getDevices();
    assert.deepEqual(sent, [{ op: 'voiceDevicesAsk' }]);
    voice.receiveDevices({ inputs: ['USB Mic'], outputs: ['Headphones'] });
    assert.deepEqual(await pending, { inputs: ['USB Mic'], outputs: ['Headphones'] });
    assert.ok(cleared !== null);
  } finally {
    globalThis.setTimeout = origSetTimeout;
    globalThis.clearTimeout = origClearTimeout;
  }
});

test('resetSession preserves replayed native state while clearing pending device promises', async () => {
  const { voice, api } = rig();
  voice.update({
    enabled: true,
    hasMicrophone: true,
    tier: 2,
    muted: false,
    deaf: false,
    transmitting: true,
    mode: 'voice',
  });
  const pending = api.getDevices();
  voice.resetSession();
  await assert.rejects(pending, /disconnected/);
  assert.equal(api.isEnabled(), true);
  assert.equal(api.hasMicrophone(), true);
  assert.equal(api.getTier(), 'shout');
  assert.equal(api.isTransmitting(), true);
  assert.equal(api.getMode(), 'voice');
  voice.disconnect();
  assert.equal(api.isEnabled(), false);
  assert.equal(api.hasMicrophone(), false);
});
