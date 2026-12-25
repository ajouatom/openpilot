/** Seconds between two camera pictures, and a little more. */
const missed = 0.075;

/** Knows which picture a <video> shows. The callback of one video lives as long as the video. */
class Follower {
  /** Goes up with every picture the browser reports. */
  count = 0;
  private media = -1;
  /** The clock of the video when that picture came. */
  private clock = 0;

  constructor(private readonly video: HTMLVideoElement) {
    if (!('requestVideoFrameCallback' in video)) return;
    const seen = (_: number, picture: VideoFrameCallbackMetadata) => {
      this.count++;
      this.media = picture.mediaTime;
      this.clock = video.currentTime;
      video.requestVideoFrameCallback(seen);
    };
    video.requestVideoFrameCallback(seen);
  }

  /** Safari leaves reports out now and then, and some browsers have none. Then the video's clock has to do. */
  get reported() {
    return this.media >= 0 && Math.abs(this.video.currentTime - this.clock) < missed;
  }

  seconds(): number | undefined {
    if (this.video.readyState < HTMLMediaElement.HAVE_CURRENT_DATA) return;
    return this.reported ? this.media : this.video.currentTime;
  }
}

const followers = new WeakMap<HTMLVideoElement, Follower>();

export function followPicture(video: HTMLVideoElement): Follower {
  let follower = followers.get(video);
  if (!follower) followers.set(video, follower = new Follower(video));
  return follower;
}

/** Copies the picture of a <video> into a texture, once per picture. */
export class PictureTexture {
  private video?: HTMLVideoElement;
  private count = -1;
  private clock = -1;

  constructor(private readonly gl: WebGL2RenderingContext, private readonly texture: WebGLTexture) {
    gl.bindTexture(gl.TEXTURE_2D, texture);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
  }

  update(video: HTMLVideoElement): 'none' | 'same' | 'new' {
    if (video.readyState < HTMLMediaElement.HAVE_CURRENT_DATA || !video.videoWidth) return 'none';
    const { count, reported } = followPicture(video);
    const clock = video.currentTime;
    const same = video === this.video && count === this.count && (reported || clock === this.clock);
    if (same) return 'same';
    const { gl } = this;
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_2D, this.texture);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, video);
    [this.video, this.count, this.clock] = [video, count, clock];
    return 'new';
  }
}
