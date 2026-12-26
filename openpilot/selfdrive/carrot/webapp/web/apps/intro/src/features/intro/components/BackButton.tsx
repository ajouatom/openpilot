import { Button } from '@carrot/ui';
import { IconArrowLeft } from '@/shared/ui/icons';
import { t } from '@/shared/i18n';

interface BackButtonProps {
  label?: string;
  disabled?: boolean;
  onClick: () => void;
}

export function BackButton(props: BackButtonProps) {
  return (
    <Button disabled={props.disabled} variant="ghost" class="intro-back" onClick={() => props.onClick()}>
      <IconArrowLeft class="cw-icon--sm" />
      <span>{props.label ?? t('common.back')}</span>
    </Button>
  );
}
