import './setting-detail.css';

export function SettingFacts(props: {
  currentLabel: string; defaultLabel: string; rangeLabel: string;
  current: string; defaultValue: string; range: string;
}) {
  return (
    <dl class="setting-dialog__kv">
      <div>
        <dt>{props.currentLabel}</dt>
        <dd class="setting-dialog__kv-current">{props.current}</dd>
      </div>
      <div><dt>{props.defaultLabel}</dt><dd>{props.defaultValue}</dd></div>
      <div><dt>{props.rangeLabel}</dt><dd>{props.range}</dd></div>
    </dl>
  );
}
