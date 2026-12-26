// DEFAULT_POLYGONS and the status shape from xiaoge/v_asm_server.py.
export function visionConfigFixture() {
  return {
    width: 1928, height: 1208,
    poly_left: [[0, 550], [550, 480], [650, 950], [0, 1200]],
    poly_right: [[1378, 480], [1927, 550], [1927, 1200], [1278, 950]],
  };
}

export function visionStatusFixture() {
  const sides = {
    left: { valid: true, active: true, confidence: 0.98, updatedMonoTimeNanos: 1230000000 },
    right: { valid: true, active: false, confidence: 0.08, updatedMonoTimeNanos: 1180000000 },
  };
  return {
    bsdEnabled: true, standalone: false, integrated: true,
    model: { path: 'assets/bsd.onnx', loaded: true, error: '' },
    configured: true, configuredSides: ['left', 'right'],
    gate: {
      active: true, side: 'left', eligibleSides: ['left', 'right'], reason: '',
      laneWidth: 3.4, laneWidths: { left: 3.4, right: 3.3 },
    },
    threshold: 0.94, smoothingSeconds: 0.2, baseIntervalSeconds: 0.25,
    camera: { available: true, error: '', lastFrameAgeSeconds: 0.01 },
    imageSide: structuredClone(sides), vehicleSide: sides,
    inference: { latencyMs: 16, threadCpuMs: 11, fps: 4, count: 5, updatedMonoTimeNanos: 1230000000, lastAgeSeconds: 0.02 },
    lastInferenceAgeSeconds: 0.02,
    lane: {
      enabled: true, loaded: true, error: '', threshold: 0.25, intervalSeconds: 0.4,
      cameraAvailable: true, cameraError: '', lastFrameAgeSeconds: 0.01, resultFresh: true,
      result: {
        leftLine: 1, rightLine: 0, leftConf: 0.92, rightConf: 0.88, candidatesCount: 2,
        valid: true, error: '', updatedMonoTimeNanos: 1220000000,
      },
      inference: { latencyMs: 25, threadCpuMs: 20, fps: 2.5, count: 3, lastAgeSeconds: 0.03 },
    },
  };
}
