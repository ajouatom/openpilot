import { localizedLabel, recordSystemActivity, type SystemCatalog } from '@/entities/system';
import { locale } from '@/shared/i18n';
import { DiagnosticReport } from '@/features/diagnostic-report';
import { TerminalWorkspace } from '@/widgets/terminal';

export function TerminalSession(props: {
  catalog: SystemCatalog;
  onNotice: (message: string) => void;
}) {
  const terminal = () => props.catalog.terminal;
  const support = () => terminal().actions.find(action => action.id === 'remote-support');
  return (
    <TerminalWorkspace session={terminal()} label={localizedLabel(terminal().label, locale())}
      supportLabel={localizedLabel(support()?.label ?? terminal().label, locale())}
      onSupport={() => {
        const action = support();
        if (action) recordSystemActivity(action.message, { action: action.id, status: 'done' });
      }}
      onNotice={props.onNotice} supportExtras={() => <DiagnosticReport catalog={props.catalog} />} />
  );
}
