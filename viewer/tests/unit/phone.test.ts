// The phone screen's words and rules (src/phone/logic.ts).

import { describe, expect, it } from 'vitest';
import kitchen from '../../src/phone/kitchen.json';
import {
  aboutSeconds,
  atRest,
  itemPoseIndex,
  modeOf,
  placeOf,
  refusalText,
  statusLine,
  type PhoneItem,
} from '../../src/phone/logic';

const rice: PhoneItem = { name: 'rice', label: 'Rice', typical_s: 5.6 };
const cereal: PhoneItem = { name: 'cereal', label: 'Breakfast cereal', typical_s: null };

describe('phone logic', () => {
  it('maps every controller state to one of five modes', () => {
    expect(modeOf('idle', true)).toBe('idle');
    for (const s of ['planning', 'moving', 'stopping', 'recovering']) expect(modeOf(s, true)).toBe('moving');
    expect(modeOf('estop', true)).toBe('stopped');
    expect(modeOf('fault', true)).toBe('problem');
    expect(modeOf('something new', true)).toBe('problem');
    expect(modeOf('offline', true)).toBe('offline');
    expect(modeOf('idle', false)).toBe('offline');
    expect(modeOf(null, true)).toBe('offline');
  });

  it('says what it is doing in plain words', () => {
    expect(statusLine('idle', null)).toBe('What would you like?');
    expect(statusLine('moving', { item: rice, phase: 'running' })).toBe('Getting the rice. About 6 seconds.');
    expect(statusLine('moving', { item: cereal, phase: 'sent' })).toBe('Getting the breakfast cereal.');
    expect(statusLine('idle', { item: rice, phase: 'done' })).toBe('The rice is on the counter.');
    expect(statusLine('idle', { item: rice, phase: 'failed' })).toBe('Sorry, I could not get the rice.');
    expect(statusLine('stopped', { item: rice, phase: 'stopped' })).toBe(
      'Stopped while getting the rice. Press Start again when it is safe.',
    );
    expect(statusLine('stopped', null)).toBe('Stopped. Press Start again when it is safe.');
    expect(statusLine('offline', null)).toMatch(/cannot reach the robot/);
    expect(statusLine('problem', null)).toMatch(/ask for help/);
  });

  it('rounds the estimate up and never says zero', () => {
    expect(aboutSeconds(5.01)).toBe(' About 6 seconds.');
    expect(aboutSeconds(0.2)).toBe(' About 1 second.');
    expect(aboutSeconds(null)).toBe('');
  });

  it('turns refusals into plain words', () => {
    expect(refusalText('busy', 'Rice')).toMatch(/busy/);
    expect(refusalText('rejected', 'Rice')).toMatch(/Start again/);
    expect(refusalText('unavailable', 'Rice')).toMatch(/did not answer/);
    expect(refusalText('whatever', 'Rice')).toMatch(/went wrong/);
  });

  it('tells the shelf, the counter and the cup apart', () => {
    const home = [0.0, -0.2, 0.6];
    expect(placeOf([-0.6, 0.07, -0.42], home)).toBe('shelf'); // on the low board
    expect(placeOf([0.42, -0.16, 0.03], home)).toBe('counter'); // at a handover spot
    expect(placeOf([0.42, -0.16, 0.03])).toBe('counter'); // no tool streamed
    // On the cup over the counter (after a STOP): not on the counter, high or low.
    expect(placeOf([0.24, 0.3, 0.29], [0.24, 0.3, 0.33])).toBe('carried');
    expect(placeOf([0.42, -0.16, 0.05], [0.42, -0.16, 0.09])).toBe('carried');
    expect(placeOf([0.24, 0.3, 0.29])).toBe('carried');
    expect(placeOf(undefined)).toBe('unknown');
    expect(placeOf([Number.NaN, 0, 0])).toBe('unknown');
  });

  it('calls the arm at rest only when every joint is slower than 0.01 rad/s', () => {
    expect(atRest([0, 0.009, -0.009, 0, 0, 0])).toBe(true);
    expect(atRest([0, 0.011, 0, 0, 0, 0])).toBe(false);
    expect(atRest(undefined)).toBe(false);
    expect(atRest([])).toBe(false);
  });

  it('finds each item among the streamed bodies', () => {
    const bodies = ['shoulder_link', 'tool', 'tea', 'rice'];
    expect(itemPoseIndex(bodies, [rice, cereal])).toEqual([3, -1]);
  });

  it('has the standard kitchen items, each with a label', () => {
    expect(kitchen.items.length).toBe(8);
    for (const it of kitchen.items) {
      expect(it.name).toMatch(/^[a-z_]+$/);
      expect(it.label.length).toBeGreaterThan(0);
    }
  });
});
