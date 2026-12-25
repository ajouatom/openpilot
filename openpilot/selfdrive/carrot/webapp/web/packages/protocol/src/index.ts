import { protocolVersion, type components, type operations } from './schema.ts';

export { protocolVersion };
export { createMemory } from './memory.ts';
export { apiJson, recordingUrl, dashcamFrameUrl, dashcamFileUrl, dashcamDownloadUrl, dashcamVideoUrl, prepareDashcamVideo, readDashcamFile, readRecordingTs, readSavedTmux, guidePageBlob, navigationPreview, HttpError } from './http.ts';
export { readSoundAsset, readSoundConfig, requestRecording } from './drive.ts';
export type AssistantRequest = components['schemas']['AssistantRequest'];
export type AssistantPermissionRequest = components['schemas']['AssistantPermissionRequest'];
export type AssistantPermissionReply = components['schemas']['AssistantPermissionReply'];
export type AssistantReply = components['schemas']['AssistantReply'];
export type ScreenRecording = components['schemas']['ScreenRecording'];
export type ScreenRecordingInfo = components['schemas']['ScreenRecordingInfo'];
export type DashcamRoute = components['schemas']['DashcamRoute'];
export type DashcamSegment = components['schemas']['DashcamSegment'];
export type DashcamRoutes = components['schemas']['DashcamRoutes'];
export type DashcamSegments = components['schemas']['DashcamSegments'];
export type DashcamSources = components['schemas']['DashcamSources'];
export type DashcamDownloadPreview = components['schemas']['DashcamDownloadPreview'];
export type UploadTarget = components['schemas']['UploadTarget'];
export type UploadSelection = components['schemas']['UploadSelection'];
export type UploadPreview = components['schemas']['UploadPreview'];
export type UploadDetails = components['schemas']['UploadDetails'];
export type UploadSegmentInfo = components['schemas']['UploadSegmentInfo'];
export type UploadStart = components['schemas']['UploadStart'];
export type UploadRetry = components['schemas']['UploadRetry'];
export type DashcamFile = components['schemas']['DashcamFile'];
export type DashcamRecent = components['schemas']['DashcamRecent'];
export type CameraStatus = components['schemas']['CameraStatus'];
export type CameraMetrics = components['schemas']['CameraMetrics'];
export type CameraReport = components['schemas']['CameraReport'];
export type SoundConfig = components['schemas']['SoundConfig'];
export type SoundClip = components['schemas']['SoundClip'];
export { readJobs } from './jobs.ts';
export { updatePreferences } from './preferences.ts';
export { updateSetting } from './settings.ts';
export { connectStream, expireStream, reduceStream, type StreamState, type StreamTopic } from './stream.ts';
export {
  clearVisionConfig, saveVisionConfig, saveVisionSettings, visionConfig, visionFailure, visionSnapshot, visionStatus,
  type VisionConfig, type VisionPoint, type VisionSettings, type VisionStatus,
} from './vision.ts';
export type { operations, paths } from './schema.ts';
export type StreamFrame = components['schemas']['StreamFrame'];
export type RoadVideoStatus = components['schemas']['RoadVideoStatus'];
export type StateTopic = components['schemas']['StateTopic'];
export type StateSample = components['schemas']['StateSample'];
export type Reading = components['schemas']['Reading'];
export type WebPreferences = components['schemas']['WebPreferences'];
export type WebPreferencesPatch = components['schemas']['WebPreferencesPatch'];
export type Job = components['schemas']['Job'];
export type JobSnapshot = components['schemas']['JobSnapshot'];
export type PowerAction = components['schemas']['PowerAction'];
export type PowerPreview = components['schemas']['PowerPreview'];
export type PowerReceipt = components['schemas']['PowerReceipt'];
export type SteeringSummary = components['schemas']['SteeringSummary'];
export type DiagnosticCommand = components['schemas']['DiagnosticCommand'];
export type DiagnosticRequest = components['schemas']['DiagnosticRequest'];
export type SupportMode = components['schemas']['SupportMode'];
export type SupportAction = components['schemas']['SupportAction'];
export type SupportError = components['schemas']['SupportError'];
export type SupportOutcome = components['schemas']['SupportOutcome'];
export type SupportClose = components['schemas']['SupportClose'];
export type SupportOwnerCommand = components['schemas']['SupportOwnerCommand'];
export type SupportOwnerEvent = components['schemas']['SupportOwnerEvent'];
export type SupportPending = components['schemas']['SupportPending'];
export type SupportGuestCommand = components['schemas']['SupportGuestCommand'];
export type SupportGuestEvent = components['schemas']['SupportGuestEvent'];
export type SupportReading = components['schemas']['SupportReading'];
export type TerminalStatus = components['schemas']['TerminalStatus'];
export type TerminalControl = components['schemas']['TerminalControl'];
export type TerminalEvent = components['schemas']['TerminalEvent'];
export type HeartbeatStatus = components['schemas']['HeartbeatStatus'];
export type DiagnosticDocument = components['schemas']['DiagnosticDocument'];
export type TmuxPreview = components['schemas']['TmuxPreview'];
export type TmuxConfirmation = components['schemas']['TmuxConfirmation'];
export type TmuxReceipt = components['schemas']['TmuxReceipt'];
export type ClockRequest = components['schemas']['ClockRequest'];
export type ClockStatus = components['schemas']['ClockStatus'];
export type SshKeyStatus = components['schemas']['SshKeyStatus'];
export type SshFingerprint = components['schemas']['SshFingerprint'];
export type SshKeyLookup = components['schemas']['SshKeyLookup'];
export type SshKeyPreview = components['schemas']['SshKeyPreview'];
export type SshKeyChange = components['schemas']['SshKeyChange'];
export type ObdStatus = components['schemas']['ObdStatus'];
export type ObdEcu = components['schemas']['ObdEcu'];
export type ObdDid = components['schemas']['ObdDid'];
export type ObdTire = components['schemas']['ObdTire'];
export type ObdReply = components['schemas']['ObdReply'];
export type ObdRequest = components['schemas']['ObdRequest'];
export type ObdWatch = components['schemas']['ObdWatch'];
export type BluetoothStatus = components['schemas']['BluetoothStatus'];
export type BluetoothChange = components['schemas']['BluetoothChange'];
export type RemoteDevice = components['schemas']['RemoteDevice'];
export type RemoteConfig = components['schemas']['RemoteConfig'];
export type RemoteGestures = components['schemas']['RemoteGestures'];
export type PairPrompt = components['schemas']['PairPrompt'];
export type Health = components['schemas']['Health'];
export type Capabilities = components['schemas']['Capabilities'];
export type IntroState = components['schemas']['IntroState'];
export type IntroRequest = components['schemas']['IntroRequest'];
export type IntroPreset = components['schemas']['IntroPreset'];
export type IntroSetup = components['schemas']['IntroSetup'];
export type BackupQr = components['schemas']['BackupQr'];
export type BackupPreview = components['schemas']['BackupPreview'];
export type BackupChange = components['schemas']['BackupChange'];
export type BackupRestore = components['schemas']['BackupRestore'];
export type PreviousBackup = components['schemas']['PreviousBackup'];
export type BackupInput = components['schemas']['BackupInput'];
export type SettingsSnapshot = components['schemas']['SettingsSnapshot'];
export type StockSnapshot = components['schemas']['StockSnapshot'];
export type StockControl = components['schemas']['StockControl'];
export type StockPatch = components['schemas']['StockPatch'];
export type StockNetwork = components['schemas']['StockNetwork'];
export type SystemSnapshot = components['schemas']['SystemSnapshot'];
export type ModelSnapshot = components['schemas']['ModelSnapshot'];
export type ModelGroup = components['schemas']['ModelGroup'];
export type ModelChoice = components['schemas']['ModelChoice'];
export type GpuStatus = components['schemas']['GpuStatus'];
export type JetlinkStatus = components['schemas']['JetlinkStatus'];
export type ModelSelection = components['schemas']['ModelSelection'];
export type UpdateReport = components['schemas']['UpdateReport'];
export type UpdateState = components['schemas']['UpdateState'];
export type GitRemote = components['schemas']['GitRemote'];
export type GitRemoteChange = components['schemas']['GitRemoteChange'];
export type GitRemotes = components['schemas']['GitRemotes'];
export type GitWorktree = components['schemas']['GitWorktree'];
export type GitBranch = components['schemas']['GitBranch'];
export type GitCommit = components['schemas']['GitCommit'];
export type HistoryRequest = components['schemas']['HistoryRequest'];
export type HistoryPage = components['schemas']['HistoryPage'];
export type GitChange = components['schemas']['GitChange'];
export type GitAction = components['schemas']['GitAction'];
export type GitOutcome = components['schemas']['GitOutcome'];
export type GitResult = components['schemas']['GitResult'];
export type GitPolicyPatch = components['schemas']['GitPolicyPatch'];
export type GitPolicy = components['schemas']['GitPolicy'];
export type RebootMode = components['schemas']['RebootMode'];
export type Destination = components['schemas']['Destination'];
export type DestinationPatch = components['schemas']['DestinationPatch'];
export type DestinationState = components['schemas']['DestinationState'];
export type DestinationPlace = components['schemas']['DestinationPlace'];
export type DestinationResults = components['schemas']['DestinationResults'];
export type SearchStatus = components['schemas']['SearchStatus'];
export type MapboxKey = components['schemas']['MapboxKey'];
export type MapboxStatus = components['schemas']['MapboxStatus'];
export type MapboxKeys = components['schemas']['MapboxKeys'];
export type MapboxPatch = components['schemas']['MapboxPatch'];
export type MapboxValidation = components['schemas']['MapboxValidation'];
export type MapboxCheck = components['schemas']['MapboxCheck'];
export type MapboxCheckResult = components['schemas']['MapboxCheckResult'];
export type VehicleSnapshot = components['schemas']['VehicleSnapshot'];
export type VehicleOption = components['schemas']['VehicleOption'];
export type VehiclePatch = components['schemas']['VehiclePatch'];
export type PopularValues = components['schemas']['PopularValues'];
export type PopularDistribution = components['schemas']['PopularDistribution'];
export type SettingsAudit = components['schemas']['SettingsAudit'];
export type SettingsHistory = components['schemas']['SettingsHistory'];
export type HistoryCheck = components['schemas']['HistoryCheck'];
export type EditSource = components['schemas']['EditSource'];
export type SaveBaseline = components['schemas']['SaveBaseline'];
export type FavoritePatch = components['schemas']['FavoritePatch'];
export type ProfileIndex = components['schemas']['ProfileIndex'];
export type ProfileInfo = components['schemas']['ProfileInfo'];
export type ProfileDetail = components['schemas']['ProfileDetail'];
export type ProfileMutation = components['schemas']['ProfileMutation'];
export type ApplyProfile = components['schemas']['ApplyProfile'];
export type SettingChange = components['schemas']['SettingChange'];
export type ApiError = components['schemas']['ApiError'];
export type ApplyResult = components['schemas']['ApplyResult'];
export type ErrorCode = components['schemas']['ErrorCode'];

// An incomplete profile can report a subset. A selected restore must account
// for every requested key, even if a write or its readback was interrupted.
export function validApplyResult(value: ApplyResult | null | undefined,
  expected?: readonly string[], allowSubset = false): value is ApplyResult {
  if (!value || !Array.isArray(value.applied) || !Array.isArray(value.failed)
    || typeof value.incomplete !== 'boolean'
    || (value.history_failed !== undefined && typeof value.history_failed !== 'boolean')) return false;
  const reported = [...value.applied, ...value.failed];
  if (new Set(reported).size !== reported.length || reported.some(key => typeof key !== 'string' || !key)) return false;
  if (!expected) return true;
  const keys = new Set(expected);
  return keys.size === expected.length && reported.every(key => keys.has(key))
    && ((allowSubset && value.incomplete) || reported.length === keys.size);
}

// Untrusted or incompatible discovery data must not enable controls.
export function supportsFeature(input: unknown, feature: keyof operations): boolean {
  if (!input || typeof input !== 'object') return false;
  const meta = input as Partial<Capabilities>;
  const features = meta.supported_features;
  return meta.protocol_version === protocolVersion
    && typeof meta.server_build_id === 'string' && meta.server_build_id.trim().length > 0
    && Array.isArray(features) && features.every(name => typeof name === 'string')
    && features.includes(feature);
}
