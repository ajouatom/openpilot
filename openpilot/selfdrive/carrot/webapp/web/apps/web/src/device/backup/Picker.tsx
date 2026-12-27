import { Button } from '@carrot/ui';

type Kind = 'upload' | 'scan' | 'camera';

// The Android app opens its camera for a capture input and an image-only picker for any image type.
const accept: Record<Kind, string> = {
  upload: '.json,application/json',
  scan: 'image/png,image/jpeg,image/webp',
  camera: 'image/*',
};

/** A live camera preview needs HTTPS, so phones take a photo instead. */
export const hasCamera = () => window.matchMedia('(any-pointer: coarse)').matches;

export function BackupPicker(props: {
  kind: Kind; label: string; disabled?: boolean; primary?: boolean; autofocus?: boolean; inspect: (file: File) => void;
}) {
  let input: HTMLInputElement | undefined;
  return (
    <span class="device-backup__step">
      <input hidden type="file" disabled={props.disabled} aria-label={props.label} data-backup={props.kind}
        accept={accept[props.kind]} capture={props.kind === 'camera' ? 'environment' : undefined}
        ref={(element: HTMLInputElement) => { input = element; }}
        onChange={event => {
          const file = event.currentTarget.files?.[0];
          event.currentTarget.value = '';
          if (file) props.inspect(file);
        }} />
      <Button size="sm" variant={props.primary ? 'primary' : 'secondary'} disabled={props.disabled}
        data-autofocus={props.autofocus ? '' : undefined} onClick={() => input?.click()}>{props.label}</Button>
    </span>
  );
}
