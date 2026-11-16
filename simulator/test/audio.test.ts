import { describe, expect, it, vi } from 'vitest';
import { MatchAudio, soundCueFromFilename } from '../src/audio';

describe('match sound files', () => {
  it('recognizes cue names regardless of extension case', () => {
    expect(soundCueFromFilename('match_start.wav')).toBe('match_start');
    expect(soundCueFromFilename('ENDGAME.MP3')).toBe('endgame');
  });

  it('rejects files that are not named for a supported cue', () => {
    expect(soundCueFromFilename('song.mp3')).toBeNull();
    expect(soundCueFromFilename('match_start.ogg')).toBeNull();
  });

  it('finishes the start countdown when its clip ends', () => {
    vi.stubGlobal('fetch', vi.fn(async () => new Response(null, { status: 404 })));
    vi.spyOn(URL, 'createObjectURL').mockReturnValue('blob:countdown');
    let clip: EventTarget | undefined;
    class MockAudio extends EventTarget {
      currentTime = 0;
      constructor() { super(); clip = this; }
      play() { return Promise.resolve(); }
    }
    vi.stubGlobal('Audio', MockAudio);

    try {
      const audio = new MatchAudio();
      audio.loadFiles([new File([], 'start_countdown.mp3')]);
      const onCountdownEnd = vi.fn();
      audio.play('start_countdown', onCountdownEnd);

      expect(onCountdownEnd).not.toHaveBeenCalled();
      clip?.dispatchEvent(new Event('ended'));
      expect(onCountdownEnd).toHaveBeenCalledOnce();
    } finally {
      vi.unstubAllGlobals();
      vi.restoreAllMocks();
    }
  });
});
