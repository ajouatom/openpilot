// The independent recovery server started by launch_chffrplus.sh serves HTTP at /.
export const RECOVERY_PORT = '6999';

export function recoveryAddress(source: Location | URL = location) {
  const url = new URL('/', source.origin);
  url.protocol = 'http:';
  url.port = RECOVERY_PORT;
  return url.href;
}
