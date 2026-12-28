# @carrot/ui

Solid 2 공용 컴포넌트와 아이콘을 `@carrot/ui`에서 이름으로 가져옵니다.
앱에서 `@carrot/brand/fonts.css`, `@carrot/tokens/tokens.css`, `@carrot/ui/styles.css` 순으로 불러옵니다.
이 패키지의 TypeScript와 JSX는 각 앱이 빌드합니다.

화면을 구성하는 앱에서 번역한 레이블과 오류 문구를 전달합니다.
`SkipLink`의 대상에는 `tabindex="-1"`을 지정합니다.
`Checkbox`와 `Radio`에는 `label`이나 `ariaLabel`이 필요합니다.
`TabPanel`과 `TabPanels`는 `Tabs`의 일부입니다.

공개 컴포넌트를 추가할 때는 [공개 목록](src/index.ts), [메타데이터](src/meta.ts)와
[갤러리 예제](../../apps/gallery/examples.tsx)를 함께 갱신합니다.
웹 워크스페이스에서 `pnpm --filter @carrot/gallery check`로
`@carrot/ui/meta`의 이름, 상태, 토큰 목록과 예제 등록 여부를 확인합니다.
