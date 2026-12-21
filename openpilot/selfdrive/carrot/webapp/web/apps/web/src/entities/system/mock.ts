import { systemTaskNames } from './model';
import type { SystemCatalog } from './types';

/**
 * Mock system task catalog behind the System gateway. The destructive and
 * maintenance actions stay simulations until 7000 server/device adapters exist.
 */
const updateAvailable = false;
const accelerator: SystemCatalog['accelerator'] = { kind: 'egpu', connected: true };
const acceleratorName = accelerator.kind === 'jetson' ? 'Jetson' : 'eGPU';
const connection = accelerator.connected
  ? { ko: `${acceleratorName} 연결됨`, en: `${acceleratorName} connected`, 'zh-Hans': `${acceleratorName} 已连接` }
  : { ko: `${acceleratorName} 연결 끊김`, en: `${acceleratorName} disconnected`, 'zh-Hans': `${acceleratorName} 已断开` };

export const SYSTEM_MOCK: SystemCatalog = {
  accelerator,
  // Match the uptime at the start of the recorded terminal sample.
  runtime: { boot_time: new Date(Date.now() - (3 * 60 + 42) * 60_000).toISOString() },
  updateAvailable,
  summaries: [
    {
      id: 'update',
      name: systemTaskNames.update,
      description: {
        ko: '릴리스 확인과 Git 브랜치 관리',
        en: 'Release checks and Git branch management',
        'zh-Hans': '版本检查与 Git 分支管理',
      },
      status: updateAvailable
        ? { ko: '업데이트 가능', en: 'Update available', 'zh-Hans': '有可用更新' }
        : { ko: 'v0.9.2 · 최신', en: 'v0.9.2 · Up to date', 'zh-Hans': 'v0.9.2 · 最新' },
    },
    {
      id: 'models',
      name: systemTaskNames.models,
      description: {
        ko: '모델 라이브러리와 재컴파일',
        en: 'Model library and recompilation',
        'zh-Hans': '模型库与重新编译',
      },
      status: connection,
    },
    {
      id: 'backup',
      name: systemTaskNames.backup,
      description: {
        ko: '설정 파일·QR 백업과 복원',
        en: 'Settings file and QR backup or restore',
        'zh-Hans': '设置文件与二维码备份恢复',
      },
    },
    {
      id: 'diagnostics',
      name: systemTaskNames.diagnostics,
      description: {
        ko: '리모컨·내비게이션·SSH·기기 정보',
        en: 'Remotes, navigation, SSH, device info',
        'zh-Hans': '遥控器、导航、SSH、设备信息',
      },
      status: { ko: '정상', en: 'Healthy', 'zh-Hans': '正常' },
    },
    {
      id: 'danger',
      name: systemTaskNames.danger,
      description: {
        ko: '재부팅, 설정·보정 초기화, 데이터 삭제',
        en: 'Reboot, settings/calibration reset, and data cleanup',
        'zh-Hans': '重启、重置设置与校准、清理数据',
      },
      statusTemplate: { ko: '{count}개', en: '{count} items', 'zh-Hans': '{count} 项' },
    },
  ],
  deviceStatus: [
    {
      id: 'software',
      label: { ko: '소프트웨어', en: 'Software', 'zh-Hans': '软件' },
      value: { ko: 'v0.9.2 (04c3bc808)', en: 'v0.9.2 (04c3bc808)', 'zh-Hans': 'v0.9.2 (04c3bc808)' },
    },
    {
      id: 'model',
      label: { ko: '주행 모델', en: 'Driving model', 'zh-Hans': '驾驶模型' },
      value: { ko: 'N16 Nav', en: 'N16 Nav', 'zh-Hans': 'N16 Nav' },
    },
    {
      id: 'thermal',
      label: { ko: '기기 온도', en: 'Device temp', 'zh-Hans': '设备温度' },
      value: { ko: '정상 · 52°C', en: 'Normal · 52°C', 'zh-Hans': '正常 · 52°C' },
    },
  ],
  deviceInfo: [
    {
      id: 'identity',
      title: { ko: '기기 식별', en: 'Device identity', 'zh-Hans': '设备标识' },
      rows: [
        {
          id: 'imei',
          label: { ko: 'IMEI', en: 'IMEI', 'zh-Hans': 'IMEI' },
          // Synthetic device identifier for the masked support summary.
          value: { ko: 'DEMO-IMEI', en: 'DEMO-IMEI', 'zh-Hans': 'DEMO-IMEI' },
          mono: true,
        },
        {
          id: 'dongle',
          label: { ko: '동글 ID', en: 'Dongle ID', 'zh-Hans': 'Dongle ID' },
          value: { ko: 'DEMO-DONGLE', en: 'DEMO-DONGLE', 'zh-Hans': 'DEMO-DONGLE' },
          mono: true,
        },
        {
          id: 'serial',
          label: { ko: '시리얼', en: 'Serial', 'zh-Hans': '序列号' },
          value: { ko: 'DEMO-SERIAL', en: 'DEMO-SERIAL', 'zh-Hans': 'DEMO-SERIAL' },
          mono: true,
        },
        {
          id: 'mount',
          label: { ko: '장착 위치', en: 'Mount position', 'zh-Hans': '安装位置' },
          value: { ko: '전면 중앙 (+0.02°)', en: 'Front center (+0.02°)', 'zh-Hans': '前部居中 (+0.02°)' },
        },
      ],
    },
    {
      id: 'software',
      title: { ko: '소프트웨어', en: 'Software', 'zh-Hans': '软件' },
      rows: [
        {
          id: 'branch',
          label: { ko: '브랜치', en: 'Branch', 'zh-Hans': '分支' },
          value: { ko: '—', en: '—', 'zh-Hans': '—' },
          mono: true,
        },
        {
          id: 'commit',
          label: { ko: '커밋', en: 'Commit', 'zh-Hans': '提交' },
          value: { ko: '04c3bc808', en: '04c3bc808', 'zh-Hans': '04c3bc808' },
          mono: true,
        },
        {
          id: 'updated',
          label: { ko: '최근 업데이트', en: 'Last updated', 'zh-Hans': '最近更新' },
          value: { ko: '어제 21:10', en: 'Yesterday 21:10', 'zh-Hans': '昨天 21:10' },
        },
      ],
    },
    {
      id: 'network',
      title: { ko: '네트워크', en: 'Network', 'zh-Hans': '网络' },
      rows: [
        {
          id: 'sim',
          label: { ko: 'SIM 상태', en: 'SIM state', 'zh-Hans': 'SIM 状态' },
          value: { ko: 'ABSENT', en: 'ABSENT', 'zh-Hans': 'ABSENT' },
          mono: true,
        },
        {
          id: 'ip',
          label: { ko: '로컬 IP', en: 'Local IP', 'zh-Hans': '本地 IP' },
          value: { ko: '—', en: '—', 'zh-Hans': '—' },
          mono: true,
        },
      ],
    },
  ],
  recent: [
    {
      id: 'recent-upload',
      title: {
        ko: '대시캠 2개 구간 전송 완료',
        en: '2 dashcam segments sent',
        'zh-Hans': '已发送 2 个行车记录片段',
      },
      time: { ko: '1시간 전', en: '1 hour ago', 'zh-Hans': '1 小时前' },
    },
    {
      id: 'recent-backup',
      title: { ko: '설정 백업 저장됨', en: 'Settings backup saved', 'zh-Hans': '设置备份已保存' },
      time: { ko: '어제', en: 'Yesterday', 'zh-Hans': '昨天' },
    },
    {
      id: 'recent-update',
      title: {
        ko: '업데이트 확인 · 새 커밋 2개',
        en: 'Update check · 2 new commits',
        'zh-Hans': '检查更新 · 2 个新提交',
      },
      time: { ko: '2일 전', en: '2 days ago', 'zh-Hans': '2 天前' },
    },
  ],
  update: {
    actions: [
      {
        id: 'check',
        tone: 'primary',
        label: { ko: '업데이트 확인', en: 'Check for updates', 'zh-Hans': '检查更新' },
        message: {
          ko: '업데이트 확인 (시뮬레이션)',
          en: 'Update check (simulated)',
          'zh-Hans': '检查更新（模拟）',
        },
      },
      {
        id: 'install',
        command: 'git pull',
        label: { ko: '업데이트 설치', en: 'Install update', 'zh-Hans': '安装更新' },
        message: {
          ko: '업데이트 설치 (시뮬레이션)',
          en: 'Update install (simulated)',
          'zh-Hans': '安装更新（模拟）',
        },
      },
    ],
    quick: [
      {
        id: 'switch-branch',
        size: 'sm',
        label: { ko: '브랜치 변경', en: 'Switch branch', 'zh-Hans': '切换分支' },
        message: {
          ko: '브랜치 변경 (시뮬레이션)',
          en: 'Branch switch (simulated)',
          'zh-Hans': '切换分支（模拟）',
        },
      },
      {
        id: 'git-log',
        command: 'git log',
        size: 'sm',
        label: {
          ko: '커밋 기록',
          en: 'Commit history',
          'zh-Hans': '提交记录',
        },
        message: {
          ko: '커밋 기록 (시뮬레이션)',
          en: 'Commit history (simulated)',
          'zh-Hans': '提交记录（模拟）',
        },
      },
    ],
    advanced: [
      {
        id: 'change-repo',
        size: 'sm',
        label: { ko: '저장소 변경', en: 'Change repository', 'zh-Hans': '更改仓库' },
        message: {
          ko: '저장소 변경 (시뮬레이션)',
          en: 'Change repository (simulated)',
          'zh-Hans': '更改仓库（模拟）',
        },
      },
      {
        id: 'git-sync',
        command: 'git sync',
        size: 'sm',
        label: { ko: '브랜치 동기화', en: 'Sync branch', 'zh-Hans': '同步分支' },
        message: {
          ko: '브랜치 동기화 (시뮬레이션)',
          en: 'Branch sync (simulated)',
          'zh-Hans': '同步分支（模拟）',
        },
        confirm: {
          title: { ko: '브랜치 동기화', en: 'Sync branch', 'zh-Hans': '同步分支' },
          body: {
            ko: '현재 브랜치만 남기고 다른 로컬 브랜치를 삭제한 뒤 원격 목록을 새로 고칩니다.',
            en: 'Delete all other local branches and refresh the remote list. Keep the current branch.',
            'zh-Hans': '仅保留当前分支，删除其他本地分支并刷新远程列表。',
          },
        },
      },
      {
        id: 'git-reset',
        command: 'git reset',
        size: 'sm',
        label: {
          ko: '변경 되돌리기',
          en: 'Reset changes',
          'zh-Hans': '重置更改',
        },
        message: {
          ko: '변경 되돌리기 (시뮬레이션)',
          en: 'Changes reset (simulated)',
          'zh-Hans': '重置更改（模拟）',
        },
        confirm: {
          title: { ko: '변경 되돌리기', en: 'Reset changes', 'zh-Hans': '重置更改' },
          body: {
            ko: '선택한 기준으로 코드 변경을 되돌립니다. 수정 내용이 사라질 수 있습니다.',
            en: 'Reset code changes to the selected base. Edited files may be lost.',
            'zh-Hans': '将代码更改重置到所选基准，修改内容可能会丢失。',
          },
        },
      },
      {
        id: 'reset-repo',
        size: 'sm',
        label: { ko: '저장소 초기화', en: 'Reset repository', 'zh-Hans': '重置仓库' },
        message: {
          ko: '저장소 초기화 (시뮬레이션)',
          en: 'Repository reset (simulated)',
          'zh-Hans': '重置仓库（模拟）',
        },
        confirm: {
          title: { ko: '저장소 초기화', en: 'Reset repository', 'zh-Hans': '重置仓库' },
          body: {
            ko: '로컬 변경을 버리고 원격 저장소 상태로 되돌립니다.',
            en: 'Discard local changes and return to the remote repository state.',
            'zh-Hans': '丢弃本地更改并恢复到远程仓库状态。',
          },
        },
      },
    ],
  },
  models: {
    meta: {
      ko: `${connection.ko} · 모델 {count}`,
      en: `${connection.en} · {count} models`,
      'zh-Hans': `${connection['zh-Hans']} · {count} 个模型`,
    },
    rows: [
      {
        id: 'hgnr',
        name: 'HGNR v3',
        description: { ko: 'eGPU · TensorRT', en: 'eGPU · TensorRT', 'zh-Hans': 'eGPU · TensorRT' },
        status: { ko: '사용 중', en: 'In use', 'zh-Hans': '使用中' },
      },
      {
        id: 'onnx-lane',
        name: 'ONNX 차선',
        description: { ko: 'Jetson', en: 'Jetson', 'zh-Hans': 'Jetson' },
        status: { ko: '사용 중', en: 'In use', 'zh-Hans': '使用中' },
      },
    ],
    actions: [
      {
        id: 'library',
        label: { ko: '모델 라이브러리', en: 'Model library', 'zh-Hans': '模型库' },
        message: {
          ko: '모델 라이브러리 (시뮬레이션)',
          en: 'Model library (simulated)',
          'zh-Hans': '模型库（模拟）',
        },
      },
      {
        id: 'recompile',
        label: { ko: '재컴파일', en: 'Recompile', 'zh-Hans': '重新编译' },
        message: {
          ko: '모델 재컴파일 (시뮬레이션)',
          en: 'Model recompile (simulated)',
          'zh-Hans': '模型重新编译（模拟）',
        },
        confirm: {
          title: { ko: '모델 재컴파일', en: 'Recompile models', 'zh-Hans': '重新编译模型' },
          body: {
            ko: '모델을 다시 컴파일합니다. 몇 분이 걸립니다.',
            en: 'Recompile the models. This takes a few minutes.',
            'zh-Hans': '将重新编译模型，需要几分钟。',
          },
        },
      },
      {
        id: 'restart-egpu',
        label: { ko: 'eGPU 재시작', en: 'Restart eGPU', 'zh-Hans': '重启 eGPU' },
        message: {
          ko: 'eGPU 재시작 (시뮬레이션)',
          en: 'eGPU restart (simulated)',
          'zh-Hans': 'eGPU 重启（模拟）',
        },
        confirm: {
          title: { ko: 'eGPU 재시작', en: 'Restart eGPU', 'zh-Hans': '重启 eGPU' },
          body: {
            ko: 'eGPU 프로세스를 재시작합니다.',
            en: 'Restart the eGPU process.',
            'zh-Hans': '重启 eGPU 进程。',
          },
        },
      },
    ],
  },
  backup: {
    meta: {
      ko: '마지막 백업 어제 21:10',
      en: 'Last backup Yesterday 21:10',
      'zh-Hans': '上次备份 昨天 21:10',
    },
    rows: [
      {
        id: 'backup-file',
        title: { ko: '파일로 백업', en: 'Backup to file', 'zh-Hans': '备份到文件' },
        description: {
          ko: '설정 값을 JSON 파일로 내려받습니다.',
          en: 'Download settings values as a JSON file.',
          'zh-Hans': '将设置值下载为 JSON 文件。',
        },
        action: {
          id: 'backup-file',
          size: 'sm',
          label: { ko: '백업', en: 'Back up', 'zh-Hans': '备份' },
          message: {
            ko: '파일 백업 (시뮬레이션)',
            en: 'File backup (simulated)',
            'zh-Hans': '文件备份（模拟）',
          },
        },
      },
      {
        id: 'restore-file',
        title: { ko: '파일에서 복원', en: 'Restore from file', 'zh-Hans': '从文件恢复' },
        description: {
          ko: '백업 파일을 선택해 적용합니다.',
          en: 'Choose a backup file and apply it.',
          'zh-Hans': '选择备份文件并应用。',
        },
        action: {
          id: 'restore-file',
          size: 'sm',
          label: { ko: '복원', en: 'Restore', 'zh-Hans': '恢复' },
          message: {
            ko: '파일 선택 (시뮬레이션)',
            en: 'File picker (simulated)',
            'zh-Hans': '选择文件（模拟）',
          },
        },
      },
      {
        id: 'qr-backup',
        title: { ko: 'QR 백업', en: 'QR backup', 'zh-Hans': '二维码备份' },
        description: {
          ko: 'QR 코드를 표시해 다른 기기에 설정을 전달합니다.',
          en: 'Show a QR code to pass settings to another device.',
          'zh-Hans': '显示二维码，将设置传递到其他设备。',
        },
        action: {
          id: 'qr-backup',
          size: 'sm',
          label: { ko: '표시', en: 'Show', 'zh-Hans': '显示' },
          message: {
            ko: 'QR 백업 (시뮬레이션)',
            en: 'QR backup (simulated)',
            'zh-Hans': '二维码备份（模拟）',
          },
        },
      },
      {
        id: 'qr-restore',
        title: { ko: 'QR 복원', en: 'QR restore', 'zh-Hans': '二维码恢复' },
        description: {
          ko: 'QR 이미지나 텍스트에서 설정을 불러옵니다.',
          en: 'Load settings from a QR image or text.',
          'zh-Hans': '从二维码图片或文本中载入设置。',
        },
        action: {
          id: 'qr-restore',
          size: 'sm',
          label: { ko: '스캔', en: 'Scan', 'zh-Hans': '扫描' },
          message: {
            ko: 'QR 복원 (시뮬레이션)',
            en: 'QR restore (simulated)',
            'zh-Hans': '二维码恢复（模拟）',
          },
        },
      },
      {
        id: 'copy-values',
        title: { ko: '값 복사', en: 'Copy values', 'zh-Hans': '复制设置值' },
        description: {
          ko: '현재 설정 값을 텍스트로 복사합니다.',
          en: 'Copy current settings values as text.',
          'zh-Hans': '将当前设置值复制为文本。',
        },
        action: {
          id: 'copy-values',
          size: 'sm',
          label: { ko: '복사', en: 'Copy', 'zh-Hans': '复制' },
          message: {
            ko: '설정 값 복사 (시뮬레이션)',
            en: 'Settings copy (simulated)',
            'zh-Hans': '复制设置值（模拟）',
          },
        },
      },
      {
        id: 'view-values',
        title: { ko: '값 보기', en: 'View values', 'zh-Hans': '查看设置值' },
        description: {
          ko: '현재 설정 값을 텍스트로 확인합니다.',
          en: 'View current settings values as text.',
          'zh-Hans': '以文本形式查看当前设置值。',
        },
        action: {
          id: 'view-values',
          size: 'sm',
          label: { ko: '보기', en: 'View', 'zh-Hans': '查看' },
          message: {
            ko: '설정 값 보기 (시뮬레이션)',
            en: 'Settings view (simulated)',
            'zh-Hans': '查看设置值（模拟）',
          },
        },
      },
    ],
  },
  diagnostics: {
    rows: [
      {
        id: 'chatgpt',
        connection: true,
        title: { ko: 'ChatGPT 도우미', en: 'ChatGPT assistant', 'zh-Hans': 'ChatGPT 助手' },
        description: {
          ko: '설정 질문 도우미',
          en: 'Settings Q&A helper',
          'zh-Hans': '设置问答助手',
        },
        message: {
          ko: 'ChatGPT 도우미 (시뮬레이션)',
          en: 'ChatGPT assistant (simulated)',
          'zh-Hans': 'ChatGPT 助手（模拟）',
        },
      },
      {
        id: 'ssh-keys',
        connection: true,
        result: {
          ko: '등록된 공개 키 수만 표시합니다. 키 내용은 조회하지 않았습니다.',
          en: 'Only the number of registered public keys is shown. Key contents were not read.',
          'zh-Hans': '仅显示已注册的公钥数量，未读取密钥内容。',
        },
        title: { ko: 'SSH 키', en: 'SSH keys', 'zh-Hans': 'SSH 密钥' },
        description: {
          ko: '원격 접속 공개 키',
          en: 'Public keys for remote access',
          'zh-Hans': '远程访问公钥',
        },
        status: { ko: '1개', en: '1 key', 'zh-Hans': '1 个' },
        message: { ko: 'SSH 키 (시뮬레이션)', en: 'SSH keys (simulated)', 'zh-Hans': 'SSH 密钥（模拟）' },
      },
      {
        id: 'mapbox-token',
        connection: true,
        title: { ko: 'Mapbox 토큰', en: 'Mapbox token', 'zh-Hans': 'Mapbox 令牌' },
        description: {
          ko: '목적지 검색·지도 표시',
          en: 'Destination search and maps',
          'zh-Hans': '目的地搜索与地图显示',
        },
        status: { ko: '설정됨', en: 'Configured', 'zh-Hans': '已配置' },
        message: {
          ko: 'Mapbox 토큰 (시뮬레이션)',
          en: 'Mapbox token (simulated)',
          'zh-Hans': 'Mapbox 令牌（模拟）',
        },
      },
      {
        id: 'upload',
        connection: true,
        title: { ko: '업로드 서버', en: 'Upload server', 'zh-Hans': '上传服务器' },
        description: { ko: '로그 전송 주소와 연결 확인', en: 'Log destination and connection test', 'zh-Hans': '日志上传地址和连接测试' },
        message: { ko: '로그 전송 설정', en: 'Log upload preferences', 'zh-Hans': '日志上传设置' },
      },
      {
        id: 'system-console',
        result: {
          ko: '브랜치와 기기 가동 시간의 예시 출력입니다.',
          en: 'Sample branch and device uptime output.',
          'zh-Hans': '以下为分支和设备运行时间的示例输出。',
        },
        title: { ko: '시스템 콘솔', en: 'System console', 'zh-Hans': '系统控制台' },
        description: {
          ko: '진단 명령 콘솔',
          en: 'Diagnostic command console',
          'zh-Hans': '诊断命令控制台',
        },
        message: {
          ko: '시스템 콘솔 (시뮬레이션)',
          en: 'System console (simulated)',
          'zh-Hans': '系统控制台（模拟）',
        },
      },
      {
        id: 'tmux-capture',
        result: {
          ko: '현재 모의 세션의 출력입니다. 보고서에는 이 로그를 넣지 않습니다.',
          en: 'Current simulated session output. This log is excluded from the report.',
          'zh-Hans': '当前模拟会话输出。报告不包含此日志。',
        },
        title: { ko: 'tmux 캡처', en: 'tmux capture', 'zh-Hans': 'tmux 捕获' },
        description: {
          ko: '현재 터미널 세션 로그를 캡처합니다.',
          en: 'Capture the current terminal session log.',
          'zh-Hans': '捕获当前终端会话日志。',
        },
        message: {
          ko: 'tmux 캡처 (시뮬레이션)',
          en: 'tmux capture (simulated)',
          'zh-Hans': 'tmux 捕获（模拟）',
        },
      },
      {
        id: 'tmux-send',
        result: {
          ko: '전송 전 미리보기입니다. 로그를 전송하지 않았습니다.',
          en: 'Preview only. No logs were sent.',
          'zh-Hans': '仅预览，未发送日志。',
        },
        title: { ko: 'tmux 전송', en: 'tmux send', 'zh-Hans': 'tmux 发送' },
        description: {
          ko: '전송할 모의 로그를 미리 확인합니다.',
          en: 'Preview the simulated log before sending.',
          'zh-Hans': '预览待发送的模拟终端日志。',
        },
        message: {
          ko: 'tmux 전송 (시뮬레이션)',
          en: 'tmux send (simulated)',
          'zh-Hans': 'tmux 发送（模拟）',
        },
      },
      {
        id: 'time-sync',
        result: {
          ko: '모의 시계의 시간 차이를 0초로 맞췄습니다. 실제 기기 시계는 그대로입니다.',
          en: 'The simulated clock offset is now zero. The device clock was not changed.',
          'zh-Hans': '模拟时钟偏差已归零。实际设备时钟未更改。',
        },
        title: { ko: '시간 동기화', en: 'Sync time', 'zh-Hans': '同步时间' },
        description: {
          ko: '브라우저 시간으로 기기 시계 동기화',
          en: 'Sync device clock with browser time',
          'zh-Hans': '使用浏览器时间同步设备时钟',
        },
        message: {
          ko: '시간 동기화 (시뮬레이션)',
          en: 'Time synced (simulated)',
          'zh-Hans': '时间已同步（模拟）',
        },
      },
      {
        id: 'device-info',
        title: { ko: '기기 정보', en: 'Device info', 'zh-Hans': '设备信息' },
        description: {
          ko: '모델·시리얼·인증',
          en: 'Model, serial, certification',
          'zh-Hans': '型号、序列号与认证',
        },
        message: {
          ko: '기기 정보 (시뮬레이션)',
          en: 'Device info (simulated)',
          'zh-Hans': '设备信息（模拟）',
        },
      },
    ],
  },
  terminal: {
    meta: {
      ko: '전체 화면 작업 영역',
      en: 'Full-screen workspace',
      'zh-Hans': '全屏工作区',
    },
    label: {
      ko: '터미널 세션',
      en: 'Terminal session',
      'zh-Hans': '终端会话',
    },
    path: '/data/openpilot',
    prompt: 'demo:/data/openpilot$ ',
    content:
      'demo:/data/openpilot$ git status --short --branch\n' +
      '## main...origin/main\n' +
      'demo:/data/openpilot$ uptime\n' +
      ' 08:12:04 up 3:42, 1 user, load average: 0.42, 0.38, 0.35\n' +
      'demo:/data/openpilot$',
    actions: [
      {
        id: 'remote-support',
        label: { ko: '원격 지원 시작', en: 'Start remote support', 'zh-Hans': '开始远程支持' },
        message: {
          ko: '원격 지원 세션 (시뮬레이션)',
          en: 'Remote support session (simulated)',
          'zh-Hans': '远程支持会话（模拟）',
        },
      },
    ],
  },
  danger: {
    groups: [
      {
        id: 'power',
        title: { ko: '전원', en: 'Power', 'zh-Hans': '电源' },
        rows: [
          {
            id: 'reboot',
            verb: { ko: '재시작', en: 'Restart', 'zh-Hans': '重启' },
            title: { ko: '재부팅', en: 'Reboot', 'zh-Hans': '重启' },
            description: {
              ko: '기기를 다시 시작합니다.',
              en: 'Restart the device.',
              'zh-Hans': '重新启动设备。',
            },
            message: { ko: '재부팅 (시뮬레이션)', en: 'Reboot (simulated)', 'zh-Hans': '重启（模拟）' },
          },
          {
            id: 'power-off',
            verb: { ko: '끄기', en: 'Shut down', 'zh-Hans': '关机' },
            title: { ko: '전원 끄기', en: 'Power off', 'zh-Hans': '关机' },
            description: {
              ko: '기기 전원을 내립니다.',
              en: 'Turn off device power.',
              'zh-Hans': '关闭设备电源。',
            },
            message: { ko: '전원 끄기 (시뮬레이션)', en: 'Power off (simulated)', 'zh-Hans': '关机（模拟）' },
          },
        ],
      },
      {
        id: 'restore',
        title: { ko: '재빌드와 초기화', en: 'Rebuild and reset', 'zh-Hans': '重新构建与重置' },
        rows: [
          {
            id: 'rebuild-all',
            verb: { ko: '재빌드', en: 'Rebuild', 'zh-Hans': '重新构建' },
            title: { ko: '전체 재빌드', en: 'Rebuild all', 'zh-Hans': '全部重新构建' },
            description: {
              ko: '앱과 모델, 의존성을 다시 빌드합니다.',
              en: 'Rebuild the app, models, and dependencies.',
              'zh-Hans': '重新构建应用、模型和依赖项。',
            },
            message: {
              ko: '전체 재빌드 (시뮬레이션)',
              en: 'Rebuild All (simulated)',
              'zh-Hans': '全部重新构建（模拟）',
            },
          },
          {
            id: 'reset-settings',
            verb: { ko: '초기화', en: 'Reset', 'zh-Hans': '重置' },
            title: { ko: '전체 설정 초기화', en: 'Reset all settings', 'zh-Hans': '重置所有设置' },
            description: {
              ko: '모든 Carrot 설정 값을 기본값으로 되돌립니다.',
              en: 'Restore all Carrot settings to their factory defaults.',
              'zh-Hans': '将所有 Carrot 设置恢复为默认值。',
            },
            message: {
              ko: '전체 설정 초기화 (시뮬레이션)',
              en: 'Reset all settings (simulated)',
              'zh-Hans': '重置所有设置（模拟）',
            },
          },
          {
            id: 'reset-calibration',
            verb: { ko: '초기화', en: 'Reset', 'zh-Hans': '重置' },
            title: {
              ko: '캘리브레이션 초기화',
              en: 'Reset calibration',
              'zh-Hans': '重置校准',
            },
            description: {
              ko: '카메라·차량 보정을 초기화하고 다시 보정합니다.',
              en: 'Clear camera and vehicle calibration, then recalibrate.',
              'zh-Hans': '清除摄像头和车辆校准，然后重新校准。',
            },
            message: {
              ko: '캘리브레이션 초기화 (시뮬레이션)',
              en: 'Calibration reset (simulated)',
              'zh-Hans': '重置校准（模拟）',
            },
          },
        ],
      },
      {
        id: 'delete',
        title: { ko: '데이터 삭제와 앱 제거', en: 'Delete data and uninstall', 'zh-Hans': '删除数据与卸载应用' },
        rows: [
          {
            id: 'delete-videos',
            verb: { ko: '삭제', en: 'Delete', 'zh-Hans': '删除' },
            title: {
              ko: '화면 녹화 전체 삭제',
              en: 'Delete all screen recordings',
              'zh-Hans': '删除全部录屏',
            },
            description: {
              ko: '화면 녹화 파일을 모두 삭제합니다. 대시캠 구간은 남습니다.',
              en: 'Delete all screen recordings. Dashcam segments will be kept.',
              'zh-Hans': '删除全部录屏，保留行车记录片段。',
            },
            message: {
              ko: '화면 녹화 전체 삭제 (시뮬레이션)',
              en: 'All screen recordings deleted (simulated)',
              'zh-Hans': '删除全部录屏（模拟）',
            },
          },
          {
            id: 'delete-logs',
            verb: { ko: '삭제', en: 'Delete', 'zh-Hans': '删除' },
            title: {
              ko: '주행 로그와 대시캠 전체 삭제',
              en: 'Delete all drive logs and dashcam segments',
              'zh-Hans': '删除全部行驶日志和行车记录片段',
            },
            description: {
              ko: '주행 로그와 대시캠 구간을 모두 삭제합니다. 화면 녹화는 남습니다.',
              en: 'Delete all drive logs and dashcam segments. Screen recordings will be kept.',
              'zh-Hans': '删除全部行驶日志和行车记录片段，保留录屏。',
            },
            message: {
              ko: '주행 로그와 대시캠 전체 삭제 (시뮬레이션)',
              en: 'All drive logs and dashcam segments deleted (simulated)',
              'zh-Hans': '删除全部行驶日志和行车记录片段（模拟）',
            },
          },
          {
            id: 'remove-openpilot',
            verb: { ko: '제거', en: 'Uninstall', 'zh-Hans': '卸载' },
            title: { ko: 'Openpilot 제거', en: 'Remove Openpilot', 'zh-Hans': '卸载 Openpilot' },
            description: {
              ko: 'Openpilot과 설정을 제거합니다.',
              en: 'Remove Openpilot and its settings.',
              'zh-Hans': '卸载 Openpilot 及其设置。',
            },
            message: {
              ko: 'Openpilot 제거 (시뮬레이션)',
              en: 'Remove Openpilot (simulated)',
              'zh-Hans': '卸载 Openpilot（模拟）',
            },
          },
        ],
      },
    ],
  },
};
