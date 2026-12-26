import { Show, createEffect, createMemo } from 'solid-js';
import { Button, IconButton, IconSearch } from '@carrot/ui';
import { driveLayoutCopy } from '@/shared/lib/drive-copy';
import type { Locale } from '@/shared/lib/shell-copy';
import { DriveBlank } from '@/widgets/drive-workspace/tools';
import { labels as destination } from '../../destination/labels';
import type { Navi } from './session';
import './navi.css';

const ko = {
  waiting: '연결 안 됨', connecting: '연결 중', replaced: '다른 화면에서 보고 있습니다.',
  failed: '내비에 연결할 수 없습니다.', takeover: '여기서 보기', retry: '다시 연결',
  noRoute: '경로 안내 대기 중', offRoute: '경로 이탈', noMap: '지도 영상을 재생할 수 없습니다.',
  signal: '신호등', lane: '차로 안내', safety: '주행 안내', crossroad: '교차로', next: '다음 안내', left: '남은 거리 {distance}',
};
type Copy = Record<keyof typeof ko, string>;
const en: Copy = {
  waiting: 'Not connected', connecting: 'Connecting', replaced: 'Navigation is open on another screen.',
  failed: 'Navigation is unavailable.', takeover: 'View here', retry: 'Reconnect',
  noRoute: 'Waiting for a route', offRoute: 'Off route', noMap: 'Map video is unavailable.',
  signal: 'Traffic light', lane: 'Lane guidance', safety: 'Driving alert', crossroad: 'Junction', next: 'Next turn', left: '{distance} remaining',
};
const zh: Copy = {
  waiting: '未连接', connecting: '正在连接', replaced: '正在其他屏幕上查看导航。',
  failed: '无法连接导航。', takeover: '在此查看', retry: '重新连接',
  noRoute: '等待路线引导', offRoute: '偏离路线', noMap: '地图视频不可用。',
  signal: '信号灯', lane: '车道引导', safety: '驾驶提醒', crossroad: '路口', next: '下一步', left: '剩余 {distance}',
};
const labels = { ko, en, 'zh-Hans': zh };

export function NaviPane(props: {
  name: string; locale: Locale; navi: Navi;
  /** The place the device is set to, while no guidance is received. */
  place?: string;
  openDestination?: () => void;
}) {
  const { navi } = props;
  const t = () => labels[props.locale];
  const status = () => navi.status();
  const action = () => status() === 'replaced' || status() === 'failed';
  const message = () => {
    const key = status();
    return key === 'live' ? t().noRoute : t()[key];
  };
  const formats = createMemo(() => {
    const unit = (unit: string, maximumFractionDigits = 0) =>
      new Intl.NumberFormat(props.locale, { style: 'unit', unit, maximumFractionDigits }).format;
    const meters = unit('meter');
    const km = unit('kilometer', 1);
    return { distance: (n: number) => n >= 1000 ? km(n / 1000) : meters(n), minutes: unit('minute') };
  });
  const instruction = createMemo(() => {
    const data = navi.guidance();
    if (!data) return;
    const { guidanceCurrent: turn, vehicle, route, navigationStatus: nav } = data;
    const road = vehicle?.meta?.present && vehicle.roadName;
    const active = turn?.meta?.present && nav?.guidanceActive !== false;
    const title = nav?.offRoute ? t().offRoute : active && (turn.mainText || turn.roadName);
    const distance = active && turn.distanceM >= 0 && formats().distance(turn.distanceM);
    const remaining = route?.meta?.present && [
      route.remainingDistanceM >= 0 && t().left.replace('{distance}', formats().distance(route.remainingDistanceM)),
      route.remainingTimeSec >= 0 && formats().minutes(Math.ceil(route.remainingTimeSec / 60)),
    ].filter(Boolean).join(' · ');
    return {
      title: title ? [title, distance].filter(Boolean).join(' · ') : road || t().noRoute,
      remaining,
      active: nav?.guidanceActive === true,
    };
  });
  createEffect(() => props.name, name => navi.video.setAttribute('aria-label', name));

  // Prefer one rendition per location. Text guidance remains available even
  // without an image decoder or a playable map stream.
  function overlay(alt: string, ...names: string[]) {
    const selected = () => names.find(name => navi.images()[name]);
    return <Show when={selected()}>{name =>
      <img class="drive-navi__overlay" data-overlay={name()} src={navi.images()[name()]} alt={alt} />
    }</Show>;
  }
  return (
    <section class={'drive-pane drive-navi device-pane' + (instruction() ? '' : ' drive-pane--empty')} aria-label={props.name} data-map={navi.playing() ? 'live' : 'waiting'}>
      <div class="drive-navi__map" ref={node => node.appendChild(navi.video)} />
      <Show when={instruction()} fallback={
        <DriveBlank variant="pane" name={props.place ?? props.name} state={message()}
          hint={status() === 'waiting' && !props.place ? driveLayoutCopy[props.locale].driveNaviNoData : undefined}
          tone={action() ? 'unavailable' : status() === 'connecting' ? 'connecting' : 'idle'}
          action={<Show when={action()}>
            <Button size="sm" class="drive-navi__takeover" onClick={() => navi.start()}>
              {status() === 'replaced' ? t().takeover : t().retry}
            </Button>
          </Show>} />
      }>{info => <>
        <div class="drive-pane__card drive-navi__guidance">
          {overlay('', 'tbt_current_full', 'tbt_current_compact', 'center_tbt_icon')}
          <div class="drive-navi__copy">
            <Show when={info().active}><span class="drive-pane__eyebrow">{destination[props.locale].external}</span></Show>
            <strong class="drive-navi__instruction">{info().title}</strong>
            <Show when={info().remaining}><span class="drive-navi__eta">{info().remaining}</span></Show>
            <Show when={!navi.map()}><span class="drive-navi__eta">{t().noMap}</span></Show>
          </div>
          <Show when={props.openDestination}>{open =>
            <IconButton class="drive-navi__search" label={destination[props.locale].search} aria-haspopup="dialog" onClick={() => open()()}>
              <IconSearch class="cw-icon" />
            </IconButton>
          }</Show>
        </div>
        <div class="drive-navi__notices">
          {overlay(t().next, 'tbt_next', 'center_tbt_text')}
          {overlay(t().signal, 'traffic_signal')}
          {overlay(t().safety, 'safety_primary', 'safety_secondary', 'safety_section', 'center_tbt_fee')}
        </div>
        <div class="drive-navi__junction">
          {overlay(t().crossroad, 'crossroad_expanded', 'crossroad_minimized')}
          {overlay(t().lane, 'lane_bottom', 'lane_top')}
        </div>
      </>}</Show>
    </section>
  );
}
