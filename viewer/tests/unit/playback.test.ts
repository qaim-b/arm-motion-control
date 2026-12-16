import { describe, expect, it } from 'vitest';
import { Playback, SPEEDS, upperBound } from '../../src/core/playback';

function pb(start = 0, end = 10): Playback {
  const p = new Playback();
  p.setRange(start, end);
  return p;
}

describe('Playback clock', () => {
  it('advances by wall time times speed while playing', () => {
    const p = pb();
    p.play();
    p.setSpeed(2);
    p.tick(0.5);
    expect(p.t).toBeCloseTo(1);
    p.pause();
    expect(p.tick(1)).toBe(false);
    expect(p.t).toBeCloseTo(1);
  });

  it('loops by default and stops at the end when not looping', () => {
    const p = pb(2, 4);
    p.seek(3.9);
    p.play();
    p.tick(0.3);
    expect(p.t).toBeCloseTo(2.2);
    p.loop = false;
    p.seek(3.9);
    p.play();
    p.tick(0.3);
    expect(p.t).toBe(4);
    expect(p.playing).toBe(false);
    p.play(); // play at the end restarts
    expect(p.t).toBe(2);
  });

  it('clamps seek and speed', () => {
    const p = pb();
    p.seek(-5);
    expect(p.t).toBe(0);
    p.seek(50);
    expect(p.t).toBe(10);
    p.setSpeed(100);
    expect(p.speed).toBe(4);
    p.setSpeed(0.01);
    expect(p.speed).toBe(0.25);
  });

  it('steps through the speed list', () => {
    const p = pb();
    p.setSpeed(1);
    p.stepSpeed(1);
    expect(p.speed).toBe(2);
    p.stepSpeed(1);
    p.stepSpeed(1);
    expect(p.speed).toBe(SPEEDS[SPEEDS.length - 1]);
    p.setSpeed(0.25);
    p.stepSpeed(-1);
    expect(p.speed).toBe(0.25);
  });

  it('steps frame by frame, pausing, and stops at the ends', () => {
    const times = new Float64Array([0, 0.1, 0.2, 0.3]);
    const p = pb(0, 0.3);
    p.play();
    p.stepFrame(times, 4, 1);
    expect(p.playing).toBe(false);
    expect(p.t).toBeCloseTo(0.1);
    p.stepFrame(times, 4, 1);
    p.stepFrame(times, 4, 1);
    p.stepFrame(times, 4, 1);
    expect(p.t).toBeCloseTo(0.3);
    p.seek(0.15);
    p.stepFrame(times, 4, -1);
    expect(p.t).toBeCloseTo(0.1);
    p.stepFrame(times, 4, -1);
    p.stepFrame(times, 4, -1);
    expect(p.t).toBe(0);
  });

  it('live: follows the newest sample until paused, catches up after replay', () => {
    const p = pb(0, 5);
    p.live = true;
    p.goLive();
    p.setRange(0, 6);
    expect(p.t).toBe(6);
    p.pause();
    p.setRange(0, 7);
    expect(p.t).toBe(6);
    p.play();
    p.tick(0.5);
    expect(p.t).toBeCloseTo(6.5);
    p.tick(5);
    expect(p.t).toBe(7);
    expect(p.follow).toBe(true);
  });

  it('notifies listeners', () => {
    const p = pb();
    let n = 0;
    p.onChange(() => n++);
    p.play();
    p.seek(3);
    p.pause();
    expect(n).toBe(3);
  });

  it('upperBound finds the first time after t', () => {
    const times = [0, 1, 1, 2];
    expect(upperBound(times, 4, -1)).toBe(0);
    expect(upperBound(times, 4, 1)).toBe(3);
    expect(upperBound(times, 4, 5)).toBe(4);
  });
});
