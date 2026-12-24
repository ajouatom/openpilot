import brandConfig from '@carrot/brand/brand.config.json';
import { emblemUrl } from '@/shared/brand';

interface BrandLockupProps {
  label: string;
  class?: string;
}

const TOP_LABEL = brandConfig.defaults.top;
const BOTTOM_LABEL = brandConfig.defaults.bottom;

/**
 * Carrot lockup for UI chrome: the emblem artwork stays fixed, while the two
 * label slots are live text in the brand label face coloured through UI
 * tokens (so both themes share the same hierarchy and the bottom label stays
 * legible at header size).
 */
export function BrandLockup(props: BrandLockupProps) {
  return (
    <span class={props.class ? `brand-lockup ${props.class}` : 'brand-lockup'} role="img" aria-label={props.label}>
      <img
        class="brand-lockup__mark"
        src={emblemUrl}
        alt=""
        width="818"
        height="591"
        draggable={false}
      />
      <span class="brand-lockup__type" aria-hidden="true">
        <span class="brand-lockup__name">{TOP_LABEL}</span>
        <span class="brand-lockup__sub">{BOTTOM_LABEL}</span>
      </span>
    </span>
  );
}
