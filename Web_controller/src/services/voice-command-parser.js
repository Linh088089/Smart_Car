/** Deterministic Vietnamese voice-command parser. Motion results are preview-only. */

export const VOICE_COMMAND_TYPES = Object.freeze({
  FORWARD_CONTINUOUS: 'VOICE_FORWARD_CONTINUOUS',
  REVERSE_CONTINUOUS: 'VOICE_REVERSE_CONTINUOUS',
  FORWARD_DISTANCE: 'VOICE_FORWARD_DISTANCE',
  REVERSE_DISTANCE: 'VOICE_REVERSE_DISTANCE',
  STEER_LEFT: 'VOICE_STEER_LEFT',
  STEER_RIGHT: 'VOICE_STEER_RIGHT',
  STEER_CENTER: 'VOICE_STEER_CENTER',
  STOP: 'VOICE_STOP',
  RESUME: 'VOICE_RESUME',
  ESTOP: 'VOICE_ESTOP',
  SPEED_SET: 'VOICE_SPEED_SET',
  SET_PWM: 'VOICE_SET_PWM',
  SPEED_INC: 'VOICE_SPEED_INC',
  SPEED_DEC: 'VOICE_SPEED_DEC',
  STATUS: 'VOICE_STATUS',
  SPEED_QUERY: 'VOICE_SPEED_QUERY',
  ODOMETRY_QUERY: 'VOICE_ODOMETRY_QUERY',
  OFF: 'VOICE_OFF'
});

export const VOICE_DEFAULT_SPEED_MPS = 1.0;
export const VOICE_DEFAULT_STEERING_ANGLE_DEG = 15;
export const VOICE_PREVIEW_SPEED_STEP_MPS = 0.05;
// Group C live adjustment steps: PWM 10 points, velocity 0.1 m/s (directive).
export const VOICE_PWM_STEP_PCT = 10;
export const VOICE_VELOCITY_STEP_MPS = 0.10;

// These are the current firmware request limits, not validated physical limits.
// The STM32 default is still calibration_confirmed=false, so motion stays blocked.
export const CURRENT_MOTION_FIRMWARE_LIMITS = Object.freeze({
  // Commissioning 2026-11-26: physical encoder confirmed counting by odometry during manual drive.
  // Distance commands limited to 1 m; speed 0.05–0.10 m/s clamped by hardware PWM limit.
  // Continuous velocity control enabled at PWM level (no closed-loop speed); steering uses servo PWM.
  // All motion still gated by voiceCommissioning, canVoiceDrive() and ESP32 COMMISSIONING_APPROVED.
  distanceMinM: 0.10,
  distanceMaxM: 5.0,
  speedMinMps: 0.07,
  speedMaxMps: 0.90,
  encoderCalibrationConfirmed: false,         // honest nominal bounded mode (0xC2); independent 3 m calibration pending
  continuousVelocityControlAvailable: true,   // closed-loop PI now implemented (STM32 speed_controller)
  // FALSE: no measurement of the real road-wheel angle exists. The SG90 has no position feedback, so a steering command is a
  // REQUESTED SERVO ANGLE (+/-35 deg, the slider range), NOT a verified road-wheel angle. Group B steering executes without this
  // flag (it is a bounded request, not a distance/heading promise); anything that needs a physical angle (heading-based turning,
  // distance on a curve) stays blocked while this is false.
  roadWheelSteeringCalibrationConfirmed: false
});

const WORD_DIGIT = new Map([
  ['không', 0], ['mot', 1], ['một', 1], ['mốt', 1], ['hai', 2], ['ba', 3], ['bốn', 4], ['tư', 4],
  ['năm', 5], ['lăm', 5], ['sáu', 6], ['bảy', 7], ['tám', 8], ['chín', 9]
]);
const NUMBER_WORDS = new Set([...WORD_DIGIT.keys(), 'mười', 'mươi', 'trăm', 'lẻ', 'linh', 'phẩy']);

function parseIntegerWords(words) {
  if (!words.length) return null;
  if (words.length === 1 && WORD_DIGIT.has(words[0])) return WORD_DIGIT.get(words[0]);
  let total = 0;
  let current = 0;
  for (let i = 0; i < words.length; i += 1) {
    const word = words[i];
    if (WORD_DIGIT.has(word)) {
      const digit = WORD_DIGIT.get(word);
      if (words[i + 1] === 'mươi') {
        current += (digit || 1) * 10;
        i += 1;
      } else if (words[i + 1] === 'trăm') {
        current += (digit || 1) * 100;
        i += 1;
      } else {
        // Shorthand X lăm/năm → X*10 + 5 when X is a tens digit (2-9) and followed by 'lăm' or 'năm'.
        // E.g. "ba lăm" = 35, "hai lăm" = 25, "bốn lăm" = 45. Without this, the parser accumulates 3+5=8.
        const nextWord = words[i + 1];
        const isTensDigit = digit >= 2 && digit <= 9;
        if (isTensDigit && (nextWord === 'lăm' || nextWord === 'năm')) {
          current += digit * 10 + 5;
          i += 1;
        } else {
          current += digit;
        }
      }
    } else if (word === 'mười') current += 10;
    else if (word === 'mươi') current += current || 10;
    else if (word === 'trăm') current += current ? 0 : 100;
    else if (word === 'lẻ' || word === 'linh') { /* spoken separator */ }
    else return null;
  }
  total += current;
  return Number.isFinite(total) ? total : null;
}

function spokenNumber(words) {
  const point = words.indexOf('phẩy');
  if (point < 0) return parseIntegerWords(words);
  const integer = parseIntegerWords(words.slice(0, point)) ?? 0;
  const fractionWords = words.slice(point + 1);
  if (!fractionWords.length) return null;
  let fractionDigits = '';
  for (const word of fractionWords) {
    if (/^\d+$/.test(word)) fractionDigits += word;
    else if (WORD_DIGIT.has(word)) fractionDigits += String(WORD_DIGIT.get(word));
    else return null;
  }
  const value = Number(`${integer}.${fractionDigits}`);
  return Number.isFinite(value) ? value : null;
}

function normalizeSpeechNumbers(text) {
  const tokens = text.split(' ');
  const output = [];
  for (let i = 0; i < tokens.length;) {
    if (!NUMBER_WORDS.has(tokens[i])) { output.push(tokens[i]); i += 1; continue; }
    const start = i;
    while (i < tokens.length && NUMBER_WORDS.has(tokens[i])) i += 1;
    const raw = tokens.slice(start, i);
    const value = spokenNumber(raw);
    output.push(value === null ? raw.join(' ') : String(value));
  }
  return output.join(' ').replace(/(\d),(?=\d)/g, '$1.').replace(/\s+/g, ' ').trim();
}

function normalizeWords(rawText) {
  if (typeof rawText !== 'string') return '';
  let normalized = rawText.normalize('NFC').toLocaleLowerCase('vi-VN')
    .replace(/[!?;:]+/g, ' ').replace(/\s+/g, ' ').trim();
  // Conservative ASR spelling variants: only unambiguous command/unit words.
  normalized = normalized.replace(/\b(toc do|tang toc|giam toc|thang lai|trang thai|quang duong|da di|dieu khien|giong noi|khan cap)\b/g,
    token => ({ 'toc do':'tốc độ', 'tang toc':'tăng tốc', 'giam toc':'giảm tốc', 'thang lai':'thẳng lái', 'trang thai':'trạng thái', 'quang duong':'quãng đường', 'da di':'đã đi', 'dieu khien':'điều khiển', 'giong noi':'giọng nói', 'khan cap':'khẩn cấp' })[token]);
  normalized = normalized.replace(/\b(tien|lui|re|queo|dung|khong|mot|bon|tu|nam|lam|bay|tam|chin|muoi|met|giay|do|tat|xe|chay|thang|len|lai|trai|phai)\b/g,
    token => ({ tien:'tiến', lui:'lùi', re:'rẽ', queo:'quẹo', dung:'dừng', khong:'không', mot:'một', bon:'bốn', tu:'tư', nam:'năm', lam:'lăm', bay:'bảy', tam:'tám', chin:'chín', muoi:'mười', met:'mét', giay:'giây', do:'độ', tat:'tắt', xe:'xe', chay:'chạy', thang:'thẳng', len:'lên', lai:'lại', trai:'trái', phai:'phải' })[token]);
  return normalized;
}

function normalizeText(rawText) {
  let normalized = normalizeWords(rawText);
  // "phần trăm" must not be read as the number word "trăm" (100): protect it while spoken numbers are converted.
  normalized = normalized.replace(/phần\s+trăm/gu, 'phần_trăm').replace(/(\d)\s*%/g, '$1 phần_trăm');
  return normalizeSpeechNumbers(normalized).replace(/phần_trăm/gu, 'phần trăm');
}

// Percentage speech is a separate, whole-utterance grammar. Do not feed rejected
// percentages to the permissive movement/velocity extractors.
const PWM_INTENT_RE = /\bpwm\b|%|\b(?:phần trăm|phan tram)\b|(?:^|\s)(?:đặt )?giới hạn tốc độ(?:\s|$)/u;
const C3_NATURAL = /^(?:(?:đặt )?(?:giới hạn )?tốc độ|(?:tăng|giảm) tốc(?: độ)? (?:lên|xuống)) (.+?)\s*(?:%| phần trăm)$/u;
const C3_LEGACY = /^(?:(?:(?:chạy với|chạy ở|đặt(?: là)?) )?pwm|(?:tăng pwm lên|giảm pwm xuống)) (.+)$/u;

function pwmNumber(text) {
  if (/^\d+(?:[.,]\d+)?$/u.test(text)) return Number(text.replace(',', '.'));
  // The generic spoken-number normalizer accepts additive word strings (e.g.
  // "hai ba" -> 5). A command carrying a concrete PWM must not guess that value.
  const [whole, fraction, ...extra] = text.split(' phẩy ');
  if (extra.length || (fraction != null && !/^(?:(?:\d+|không|một|hai|ba|bốn|tư|năm|lăm|sáu|bảy|tám|chín)(?: |$))+$/u.test(fraction))) return NaN;
  if (!/^(?:không|một|hai|ba|bốn|tư|năm|lăm|sáu|bảy|tám|chín|một trăm|mười(?: (?:một|hai|ba|bốn|tư|năm|lăm|sáu|bảy|tám|chín))?|(?:hai|ba|bốn|tư|năm|sáu|bảy|tám|chín)(?: (?:lăm|năm)| mươi(?: (?:mốt|một|hai|ba|bốn|tư|năm|lăm|sáu|bảy|tám|chín))?))$/u.test(whole)) return NaN;
  return spokenNumber(text.split(' '));
}

function parseAbsolutePwm(rawText, words) {
  if (/[?？]/u.test(rawText) || HESITATION_RE.test(rawText) || NEGATION_RE.test(words)) return null;
  const text = words.replace(/(?:[.!])$/u, '').trim()
    .replace(/^(?:(?:hãy|vui lòng|xin|làm ơn|nhờ|bạn|em) )+/u, '')
    .replace(/^(?:cho xe |xe ơi |nào |rồi )/u, '')
    .replace(/\bphan tram\b/gu, 'phần trăm');
  const natural = C3_NATURAL.exec(text);
  const legacy = C3_LEGACY.exec(text);
  const value = natural?.[1] ?? legacy?.[1].replace(/(?:\s*%| phần trăm)$/u, '');
  if (value == null) return null;
  const pwm = pwmNumber(value.trim());
  // Check the unrounded target: 9.9 and 100.1 may not be rounded into the allowed range.
  if (!Number.isFinite(pwm) || pwm < 10 || pwm > 100) return null;
  return { type: 'SET_PWM', voiceType: VOICE_COMMAND_TYPES.SET_PWM, pwmPercent: Math.round(pwm), liveAdjust: true };
}

function numberPattern() { return String.raw`(\d+(?:[.]\d+)?)`; }

function parseSpeed(text) {
  const unitPat = String.raw`m/s|mét/giây|met/giay|mét\s+(?:trên\s+)?(?:một\s+)?giây|met\s+(?:tren\s+)?(?:mot\s+)?giay`;
  const withKeyword = text.match(new RegExp(String.raw`(?:(?:tăng|giảm)\s+tốc(?:\s+độ)?\s+(?:lên|xuống)|(?:đặt\s+)?tốc\s*độ)\s*(?:là\s+|thành\s+)?${numberPattern()}\s*(${unitPat})?(?![\p{L}\d])`, 'u'));
  const allowImplicit = !hasSpeedPhrase(text) && !/(?:^|\s)(?:âm|trừ)(?:\s|$)|-\s*\d/u.test(text);
  const match = withKeyword || (allowImplicit ? text.match(new RegExp(String.raw`(?:^|\s)${numberPattern()}\s*(${unitPat})(?![\p{L}\d])`, 'u')) : null);
  if (!match) return null;
  const value = Number(match[1]);
  const unitText = (match[2] || '').replace(/\s+/g, ' ');
  const hasMps = ['m/s', 'mét/giây', 'met/giay'].includes(unitText) || /mét (trên )?(một )?giây|met (tren )?(mot )?giay/.test(unitText);
  return { value, unit: hasMps ? 'm/s' : 'unspecified' };
}

function hasSpeedPhrase(text) { return /tốc\s*độ\s*/u.test(text); }

function parseDistance(text) {
  const speedUnitRe = String.raw`(?:m\/s|mét\/giây|met\/giay|mét\s+(?:trên\s+)?(?:một\s+)?giây|met\s+(?:tren\s+)?(?:mot\s+)?giay)`;
  const stripped = text
    .replace(new RegExp(String.raw`(?:với\s+)?tốc\s*độ\s*(?:là\s+|thành\s+)?${numberPattern()}\s*${speedUnitRe}?(?![\p{L}\d])`, 'u'), ' ')
    .replace(new RegExp(String.raw`(?:^|\s)${numberPattern()}\s*${speedUnitRe}(?![\p{L}\d])`, 'u'), ' ')
    .replace(/\s+/g, ' ')
    .trim();
  const match = stripped.match(new RegExp(String.raw`(?:^|\s)(?:tiến(?:\s+lên)?|lùi(?:\s+lại)?|chạy(?:\s+thẳng|\s+lùi|\s+tới)?|đi(?:\s+thẳng|\s+lùi|\s+tới)?)\s+${numberPattern()}\s*(mét|met|m|centimét|centimet|cm)(?!\s*\/|\s+trên\s+(?:một\s+)?giây|\s+giây|\s+s(?=\s|$))(?=\s|$)`, 'u'));
  if (!match) return null;
  const value = Number(match[1]);
  const isCm = match[2] === 'cm' || match[2].startsWith('centi');
  const distanceMeters = isCm ? value / 100 : value;
  const reverse = /(?:^|\s)(?:lùi|lùi lại|chạy lùi|đi lùi)(?:\s|$)/.test(stripped);
  return { direction: reverse ? 'REVERSE' : 'FORWARD', distanceMeters, inputValue: value, inputUnit: isCm ? 'cm' : 'm' };
}

function motionBlockers(direction, distanceMeters, speedMps) {
  const blockers = [];
  if (!CURRENT_MOTION_FIRMWARE_LIMITS.encoderCalibrationConfirmed) blockers.push('ENCODER_UNCALIBRATED');
  if (!Number.isFinite(speedMps) || speedMps <= 0) blockers.push('INVALID_SPEED');
  else if (speedMps < CURRENT_MOTION_FIRMWARE_LIMITS.speedMinMps || speedMps > CURRENT_MOTION_FIRMWARE_LIMITS.speedMaxMps)
    blockers.push('SPEED_OUTSIDE_CURRENT_FIRMWARE_LIMIT');
  if (distanceMeters != null && (!Number.isFinite(distanceMeters) || distanceMeters <= 0)) blockers.push('INVALID_DISTANCE');
  else if (distanceMeters != null && distanceMeters > CURRENT_MOTION_FIRMWARE_LIMITS.distanceMaxM) blockers.push('DISTANCE_EXCEEDS_CURRENT_FIRMWARE_LIMIT');
  if (distanceMeters == null && !CURRENT_MOTION_FIRMWARE_LIMITS.continuousVelocityControlAvailable)
    blockers.push('CONTINUOUS_VELOCITY_CONTROL_UNAVAILABLE');
  if (!CURRENT_MOTION_FIRMWARE_LIMITS.roadWheelSteeringCalibrationConfirmed) blockers.push('ROAD_WHEEL_STEERING_UNCALIBRATED');
  return blockers;
}

function motionResult(direction, distanceMeters = null, speedMps = VOICE_DEFAULT_SPEED_MPS) {
  const forward = direction === 'FORWARD';
  const blockers = motionBlockers(direction, distanceMeters, speedMps);
  return {
    type: distanceMeters == null ? 'DRIVE' : 'RUN_DISTANCE',
    voiceType: distanceMeters == null
      ? (forward ? VOICE_COMMAND_TYPES.FORWARD_CONTINUOUS : VOICE_COMMAND_TYPES.REVERSE_CONTINUOUS)
      : (forward ? VOICE_COMMAND_TYPES.FORWARD_DISTANCE : VOICE_COMMAND_TYPES.REVERSE_DISTANCE),
    direction,
    distanceMeters,
    distance_m: distanceMeters,
    requestedSpeedMps: speedMps,
    speed_mps: speedMps,
    speed_value: speedMps,
    speed_unit: 'm/s',
    execution: 'PREVIEW_ONLY',
    blockers
  };
}

/** Shared optional-parameter view of a parsed command. Missing values are null (never 0). */
export function commandParameters(cmd) {
  if (!cmd) return null;
  const velocityMps = Number.isFinite(cmd.explicitSpeedMps) ? cmd.explicitSpeedMps : null;
  return Object.freeze({
    id: cmd.voiceType ?? cmd.type,
    category: cmd.type === 'STOP' || cmd.type === 'ESTOP' ? 'SAFETY' : cmd.type === 'TURN' ? 'STEERING'
      : ['DRIVE', 'RUN_DISTANCE', 'MOVE', 'RESUME'].includes(cmd.type) ? 'MOVEMENT' : 'INFO',
    direction: cmd.direction === 'FORWARD' || cmd.direction === 'REVERSE' ? cmd.direction : null,
    steeringDirection: cmd.type === 'TURN' ? cmd.direction : null,
    steeringAngleDeg: cmd.type === 'TURN' && Number.isFinite(cmd.angleDeg) ? cmd.angleDeg : null,
    distanceMeters: Number.isFinite(cmd.distanceMeters) ? cmd.distanceMeters : null,
    durationSeconds: Number.isFinite(cmd.durationSeconds) ? cmd.durationSeconds : null,
    velocityMps,
    // VELOCITY only when the speaker explicitly gave a physical velocity; otherwise the Web PWM slider is the source.
    speedMode: velocityMps !== null ? 'VELOCITY' : 'PWM',
    speedSource: velocityMps !== null ? 'VOICE' : 'WEB',
    priority: cmd.type === 'ESTOP' ? 0 : cmd.type === 'STOP' ? 1 : 2
  });
}

// Negation, hypotheticals, past references and hesitation: never execute these as motion.
const NEGATION_RE = /(?:^|\s)(?:đừng|chớ|không|chẳng|chưa|hổng|hông|khỏi|muốn|nếu|hôm qua|hôm nay|hôm kia|ngày mai|lúc nãy|vừa rồi|hồi nãy|đã chạy|đã tiến|đã lùi)(?:\s|$)/u;
const HESITATION_RE = /\.{2,}|…/u;

/** Map natural Vietnamese phrasing onto the canonical grammar. Returns null if a guard rejects it. */
function canonicalize(text) {
  if (HESITATION_RE.test(text)) return null;
  let t = text.replace(/[,]+/g, ' ').replace(/\s+/g, ' ').trim();
  if (NEGATION_RE.test(t)) return null;
  // Conservative V6.3 ASR homophone fixes observed in real hardware logs (never rewrite negations).
  t = t.replace(/(?:^|\s)(?:rẻ|dẽ)\s+(trái|phải)(?=\s|$)/gu, (m, dir) => `${m.startsWith(' ') ? ' ' : ''}rẽ ${dir}`);
  t = t.replace(/(tốc\s*độ\s+\d+(?:\.\d+)?)\s+(?:mấy|máy)\s+trên\s+(?:giây|dây|giấy|mây)(?=\s|$)/gu, '$1 mét trên giây');
  t = t.replace(/(tốc\s*độ\s+\d+(?:\.\d+)?)\s+mấy\s+chị\s+giày(?=\s|$)/gu, '$1 mét trên giây');
  t = t.replace(/(tốc\s*độ\s+\d+(?:\.\d+)?)\s+mét\s+trên\s+(?:dây|giấy)(?=\s|$)/gu, '$1 mét trên giây');
  t = t.replace(/^(?:(?:hãy|vui lòng|xin|làm ơn|nhờ|bạn|em)\s+)+/u, '');
  t = t.replace(/^cho\s+xe\s+/u, '');
  t = t.replace(/^xe\s+(?=đi|chạy)/u, '');
  t = t.replace(/^(?:đi|chạy)\s+(?:về\s+)?phía\s+trước$/u, 'tiến');
  t = t.replace(/^(?:đi|chạy)\s+về\s+trước$/u, 'tiến');
  t = t.replace(/^(?:đi|chạy)\s+(?:về\s+)?phía\s+sau$/u, 'lùi');
  t = t.replace(/^(?:đánh|bẻ)\s+lái\s+(?:sang\s+|qua\s+)?(trái|phải)$/u, 'rẽ $1');
  t = t.replace(/^(?:rẽ|quẹo|cua)\s+(?:sang|qua)\s+(trái|phải)$/u, 'rẽ $1');
  t = t.replace(/^(?:đánh|bẻ)\s+lái\s+sang\s+(trái|phải)\s+(\d+(?:[.,]\d+)?)\s*(?:độ|do)$/u, 'rẽ $1 $2 độ');
  t = t.replace(/^(?:đánh|bẻ)\s+lái\s+sang\s+(trái|phải)$/u, 'rẽ $1');
  t = t.replace(/^(rẽ|quẹo)\s+(trái|phải)(?:\s+(\d+(?:[.,]\d+)?)\s*(?:độ|do))?\s+(?:đi|nào|nhé)$/u, (_, v, d, n) => n ? `rẽ ${d} ${n} độ` : `rẽ ${d}`);
  t = t.replace(/^rẽ\s+qua\s+(?:bên\s+)?(trái|phải)$/u, 'rẽ $1');
  t = t.replace(/^đi\s+thẳng$/u, 'thẳng lái');   // B03: centre steering only, never propulsion
  t = t.replace(/^(?:đi|chạy)\s+về\s+phía\s+trước$/u, 'tiến');
  t = t.replace(/^(?:xe\s+)?tiến\s+(?:thêm|lên nữa)$/u, 'tiến lên');
  t = t.replace(/^(?:về|trả lái về)\s+(?:tâm\s+lái|lái\s+tâm|trung\s+tâm|tâm)$/u, 'thẳng lái');
  t = t.replace(/^lái\s+về\s+(?:giữa|tâm|trung\s+tâm)$/u, 'thẳng lái');
  t = t.replace(/^(?:đánh|đưa|trả)\s+lái\s+về\s+(?:không|0)\s+độ$/u, 'thẳng lái');   // normalizeText turns "không" into the digit 0
  t = t.replace(/^(?:trả|đưa|đánh|bẻ)\s+lái\s+(?:về\s+)?(?:giữa|tâm|thẳng)$/u, 'thẳng lái');
  // ── Voice Intelligence v1: expanded natural intents. "cho xe " / "xe " prefixes are already stripped above. ──
  // A01 forward (bare "chạy"/"đi"/"tiến" are handled by the exact grammar; these are the multi-word variants)
  t = t.replace(/^xe\s+ơi\s+/u, '');
  t = t.replace(/^thôi\s+(?:chạy|đứng\s+lại|đứng\s+yên|dừng(?:\s+lại)?)(?:\s+đi)?$/u, 'dừng lại');
  t = t.replace(/^(?:nào|rồi)\s+/u, '');
  t = t.replace(/^(?:chạy|đi)\s+(?:tới|lên)(?:\s+đi)?$/u, 'tiến lên');
  t = t.replace(/^(?:chạy|đi)\s+đi$/u, 'tiến lên');
  t = t.replace(/^tiến\s+(?:tới|lên)(?:\s+đi)?$/u, 'tiến lên');
  t = t.replace(/^chạy\s+về\s+phía\s+trước(?:\s+đi)?$/u, 'tiến lên');
  // A02 reverse
  t = t.replace(/^lùi\s+(?:(?:về\s+)?(?:sau|phía\s+sau)|xuống)(?:\s+(?:đi|nhé|nào))?$/u, 'lùi lại');
  t = t.replace(/^(?:chạy|đi)\s+(?:về\s+)?phía\s+sau(?:\s+đi)?$/u, 'lùi lại');
  t = t.replace(/^lùi\s+xe\s+(?:lại|về\s+sau)(?:\s+đi)?$/u, 'lùi lại');
  t = t.replace(/^lùi\s+lại(?:\s+đi)?$/u, 'lùi lại');
  t = t.replace(/^chạy\s+về\s+phía\s+sau(?:\s+đi)?$/u, 'lùi lại');
  // A03 stop
  t = t.replace(/^(?:đứng\s+yên|ngừng(?:\s+chạy)?|thôi\s+chạy|đứng\s+lại)(?:\s+đi)?$/u, 'dừng lại');
  t = t.replace(/^dừng(?:\s+lại)?(?:\s+đi)?$/u, 'dừng lại');
  // A05 estop
  t = t.replace(/^(?:dừng|phanh)\s+ngay(?:\s+lập\s+tức)?$/u, 'dừng khẩn cấp');
  t = t.replace(/^phanh\s+khẩn\s+cấp$/u, 'dừng khẩn cấp');
  t = t.replace(/^estop$/u, 'dừng khẩn cấp');
  // A04 resume
  t = t.replace(/^(?:đi\s+tiếp|tiếp\s+tục(?:\s+(?:chạy|di\s+chuyển))?)(?:\s+đi)?$/u, 'chạy tiếp');
  t = t.replace(/^chạy\s+tiếp(?:\s+đi|\s+nào)?$/u, 'chạy tiếp');
  // B steering words
  t = t.replace(/^(?:sang|qua)\s+(trái|phải)(?:\s+đi)?$/u, 'rẽ $1');
  t = t.replace(/^(?:đánh\s+lái|lái|cua|quẹo)\s+(trái|phải)(?:\s+đi)?$/u, 'rẽ $1');
  t = t.replace(/^(trái|phải)(?:\s+đi)?$/u, 'rẽ $1');
  t = t.replace(/^(trái|phải)\s+(\d+(?:[.,]\d+)?)\s*(?:độ|do)$/u, 'rẽ $1 $2 độ');
  t = t.replace(/^(?:đánh\s+lái|lái|cua|quẹo|rẽ)\s+(trái|phải)\s+(\d+(?:[.,]\d+)?)\s*(?:độ|do)(?:\s+đi)?$/u, 'rẽ $1 $2 độ');
  t = t.replace(/^(?:về\s+giữa|về\s+trung\s+tâm|lái\s+thẳng|trả\s+lái)(?:\s+đi)?$/u, 'thẳng lái');
  t = t.replace(/^(?:đánh\s+lái(?:\s+sang)?|rẽ|quẹo)\s+(trái|phải)\s+(?:một|1)\s+chút$/u, 'rẽ $1');
  t = t.replace(/^(tăng|giảm)\s+tốc\s+độ$/u, '$1 tốc');
  // C1/C2 relative-speed variants (ASR-friendly).
  t = t.replace(/^(?:chạy\s+)?nhanh\s+hơn(?:\s+đi)?$/u, 'tăng tốc');
  t = t.replace(/^(?:chạy\s+)?chậm\s+(?:lại|hơn)(?:\s+đi)?$/u, 'giảm tốc');
  t = t.replace(/^(?:đi|chạy)\s+(?:nhanh|chậm)\s+hơn(?:\s+đi)?$/u, m => /nhanh/.test(m) ? 'tăng tốc' : 'giảm tốc');
  t = t.replace(/^(?:xe\s+)?(?:đang\s+)?chạy\s+nhanh\s+(?:bao\s+nhiêu|cỡ\s+nào)$/u, 'tốc độ hiện tại');
  t = t.replace(/^(?:xe\s+)?đang\s+(?:ở\s+)?trạng\s+thái\s+(?:nào|gì)$/u, 'trạng thái xe');
  // C4 explicit velocity without a direction: "chạy với tốc độ X", "giảm/tăng tốc (xuống|lên) X" -> "tốc độ X ..." (unit check stays in parseSpeed).
  t = t.replace(/^(?:chạy|đi)\s+(?:với\s+)?(tốc\s*độ\s+\d)/u, '$1');
  t = t.replace(/^(?:tăng|giảm)\s+tốc(?:\s+độ)?\s+(?:lên|xuống)\s+(?:tốc\s*độ\s+)?(\d)/u, 'tốc độ $1');
  t = t.replace(/^(?:xe\s+)?đã\s+(?:đi|chạy)\s+(?:được\s+)?bao\s+xa$/u, 'quãng đường đã đi');
  return t;
}


// ─────────────────────────────────────────────────────────────────────────────
// Group A v5: noise-tolerant command extraction.
//
// The Vosk model returns a free-form transcript that may contain filler words
// or background noise around the intended command. This extractor:
//   1. Strips known filler / politeness prefixes (already done by canonicalize).
//   (single-syllable words such as tiến/lùi/dừng are NOT extracted: they occur inside compounds like tiến bộ, lùi bước, dừng chân)
//   2. For each registered command phrase, checks for a token-boundary match
//      anywhere in the transcript (not just at start/end).
//   3. Uses longest-match to resolve overlapping candidates.
//   4. Requires that no negation word immediately precedes the matched phrase
//      (within a 3-token window).
//   5. Rejects contradictory motion (tiến + lùi in the same utterance).
//   6. Never extracts a simplified command from a parameterized form
//      (e.g. "tiến lên 5 mét" keeps the distance, never silently becomes bare FORWARD).
//
// A matched phrase produces the same result object as an exact-match parse so
// all existing authorization, TTS and state-machine paths are unchanged.
// ─────────────────────────────────────────────────────────────────────────────

/** Token-boundary pattern for a phrase (all words separated by one or more spaces). */
function phrasePattern(phrase) {
  // Phrases are plain Vietnamese words separated by single spaces (no regex metacharacters): split on spaces and rejoin.
  const body = phrase.split(' ').join('\\s+');
  return new RegExp('(?:^|\\s)(?:' + body + ')(?=\\s|$)', 'u');
}

/** Negation anywhere in the utterance blocks extraction (same rule as the exact-match parser; NEGATION_RE is shared). */
// Questions and quotations ("bạn nói từ tiến lên nghĩa là gì", "xe có chạy được không") talk ABOUT a command; they never are one.
const QUESTION_RE = /(?:^|\s)(?:nghĩa\s+là\s+gì|là\s+gì|có\s+.*\s+không|được\s+không|bao\s+giờ|tại\s+sao|vì\s+sao|thế\s+nào|như\s+thế\s+nào|từ|chữ|câu|nói\s+rằng|nghĩa\s+là)(?:\s|$)/u;
function utteranceNegated(text) { return NEGATION_RE.test(text) || HESITATION_RE.test(text) || QUESTION_RE.test(text); }

/** Ordered list of Group A command phrases → result-factory pairs, longest first. */
const GROUP_A_EXTRACTS = Object.freeze([
  // A05 must be checked before shorter overlaps like "dừng"
  { phrases: ['dừng khẩn cấp', 'dừng xe khẩn cấp'],
    make: () => ({ type: 'ESTOP', voiceType: VOICE_COMMAND_TYPES.ESTOP }) },
  // A04
  { phrases: ['chạy tiếp', 'tiếp tục chạy'],
    make: () => ({ type: 'RESUME', voiceType: VOICE_COMMAND_TYPES.RESUME, basicPwmCommand: true }) },
  // A01 — bare continuous forward (no distance/speed qualifier on the matched portion)
  { phrases: ['tiến lên', 'xe tiến'],
    make: () => { const r = motionResult('FORWARD', null, VOICE_DEFAULT_SPEED_MPS); r.basicPwmCommand = true; return r; } },
  // A02 — bare continuous reverse
  { phrases: ['lùi lại', 'lùi xe', 'xe lùi'],
    make: () => { const r = motionResult('REVERSE', null, VOICE_DEFAULT_SPEED_MPS); r.basicPwmCommand = true; return r; } },
  // A03
  { phrases: ['dừng lại', 'dừng xe', 'đứng lại'],
    make: () => ({ type: 'STOP', voiceType: VOICE_COMMAND_TYPES.STOP }) },
]);

/**
 * Extract the highest-priority unambiguous Group A command from an arbitrary transcript.
 * Returns null if none found, or if the transcript contains conflicting motion or negation.
 */
export function extractGroupACommand(rawText) {
  if (!rawText || typeof rawText !== 'string' || PWM_INTENT_RE.test(normalizeWords(rawText))) return null;
  const norm = normalizeText(rawText);
  if (!norm) return null;
  // normalizeText turns the word "không" into the digit 0, which would hide a negation: test the lower-cased raw text too.
  const lowered = rawText.normalize('NFC').toLocaleLowerCase('vi-VN').replace(/[,;:.!?…]+/g, ' ').replace(/\s+/g, ' ').trim();   // punctuation must not hide "không,"
  if (utteranceNegated(lowered)) return null;

  // A parameterized form ("tiến lên 5 mét", "tiến lên với tốc độ ...") must be handled by the
  // exact-match parser, never stripped to a bare command here.
  const hasDistance = /\b\d+(?:[.,]\d+)?\s*(?:mét|met|m\b|centimét|centimet|cm)(?!\s*\/|\s*trên)/u.test(norm);
  const hasVelocity = /tốc\s*độ\s*\d/u.test(norm);
  if (hasDistance || hasVelocity) return null;

  // Detect conflicting motion directions in the same utterance.
  if (utteranceNegated(norm)) return null;
  const hasForward = /(?:^|\s)(?:tiến(?:\s+lên)?|chạy\s+(?:tới|thẳng)|đi\s+(?:tới|thẳng))(?:\s|$)/u.test(norm);
  const hasReverse = /(?:^|\s)(?:lùi(?:\s+(?:lại|xe))?|chạy\s+lùi|đi\s+lùi)(?:\s|$)/u.test(norm);
  if (hasForward && hasReverse) return null;

  for (const { phrases, make } of GROUP_A_EXTRACTS) {
    for (const phrase of phrases) {
      const pat = phrasePattern(phrase);
      const m = pat.exec(norm);
      if (!m) continue;
      return make();
    }
  }
  return null;
}

/** Return a typed command, or null for unsupported/ambiguous speech. */
export function parseVietnameseCommand(rawText) {
  const words = normalizeWords(rawText);
  if (PWM_INTENT_RE.test(words)) return parseAbsolutePwm(rawText, words);
  const normalized = normalizeText(rawText);
  if (!normalized) return null;
  // Explicit "chạy với tốc độ ..." is a movement request. Bare "tốc độ ..." only sets a target.
  const forwardAtSpeed = /^chạy với tốc độ \d+(?:\.\d+)? (?:m\/s|mét\/giây|mét (?:trên )?(?:một )?giây)$/u;
  const text = canonicalize(forwardAtSpeed.test(normalized) ? normalized.replace(/^chạy/u, 'tiến') : normalized);
  if (!text) return null;
  if (/^(dừng khẩn cấp|dừng xe khẩn cấp)$/.test(text)) return { type: 'ESTOP', voiceType: VOICE_COMMAND_TYPES.ESTOP };
  if (/^(tắt điều khiển giọng nói|tắt giọng nói|tắt voice)$/.test(text)) return { type: 'VOICE_OFF', voiceType: VOICE_COMMAND_TYPES.OFF };
  if (/^(dừng|dừng xe|dừng lại|đứng lại|đứng yên|ngừng|ngừng chạy|thôi chạy|phanh|thôi|stop)$/.test(text)) return { type: 'STOP', voiceType: VOICE_COMMAND_TYPES.STOP };
  if (/^(chạy tiếp|tiếp tục chạy|chạy tiếp đi|tiếp tục chạy đi|đi tiếp|tiếp tục|tiếp tục di chuyển)$/.test(text)) return { type: 'RESUME', voiceType: VOICE_COMMAND_TYPES.RESUME, basicPwmCommand: true };
  if (/^(trạng thái xe|trạng thái)$/.test(text)) return { type: 'STATUS', voiceType: VOICE_COMMAND_TYPES.STATUS };
  if (/^(tốc độ hiện tại|đọc tốc độ)$/.test(text)) return { type: 'SPEED_QUERY', voiceType: VOICE_COMMAND_TYPES.SPEED_QUERY };
  if (/^(quãng đường đã đi|đọc quãng đường)$/.test(text)) return { type: 'ODOMETRY_QUERY', voiceType: VOICE_COMMAND_TYPES.ODOMETRY_QUERY };
  if (/^(tốc độ mặc định|đặt tốc độ mặc định)$/.test(text)) return {
    type: 'SET_SPEED', voiceType: VOICE_COMMAND_TYPES.SPEED_SET, value: VOICE_DEFAULT_SPEED_MPS,
    unit: 'm/s', requestedSpeedMps: VOICE_DEFAULT_SPEED_MPS, previewOnly: true
  };
  if (/^tăng tốc$/.test(text)) return { type: 'SPEED_INC', voiceType: VOICE_COMMAND_TYPES.SPEED_INC, previewStepMps: VOICE_PREVIEW_SPEED_STEP_MPS, pwmStepPct: VOICE_PWM_STEP_PCT, velocityStepMps: VOICE_VELOCITY_STEP_MPS, liveAdjust: true };
  if (/^giảm tốc$/.test(text)) return { type: 'SPEED_DEC', voiceType: VOICE_COMMAND_TYPES.SPEED_DEC, previewStepMps: VOICE_PREVIEW_SPEED_STEP_MPS, pwmStepPct: VOICE_PWM_STEP_PCT, velocityStepMps: VOICE_VELOCITY_STEP_MPS, liveAdjust: true };
  if (/^(quay đầu|quay xe đầu)$/.test(text)) return {
    type: 'TURN_AROUND', voiceType: 'VOICE_TURN_AROUND', executable: false,
    execution: 'PREVIEW_ONLY', blockers: ['TURN_AROUND_NOT_IMPLEMENTED', 'STEERING_UNCALIBRATED']
  };
  if (/^(thẳng lái|trả lái về tâm|đưa lái về tâm|đánh lái về không độ|lái thẳng|về tâm|về trung tâm|về tâm lái|lái về tâm)$/.test(text)) return {
    type: 'TURN', voiceType: VOICE_COMMAND_TYPES.STEER_CENTER, direction: 'CENTER', angleDeg: 0,
    basicPwmCommand: true
  };

  const steering = text.match(/^(?:rẽ|quẹo|cua)\s+(trái|phải)(?:\s+(\d+(?:[.,]\d+)?)\s*(?:độ|do))?$/u);
  if (steering) {
    const left = steering[1] === 'trái';
    const magnitude = steering[2] == null ? VOICE_DEFAULT_STEERING_ANGLE_DEG : Number(steering[2].replace(',', '.'));
    if (!Number.isFinite(magnitude) || magnitude <= 0 || magnitude > 45) return null;
    return { type: 'TURN', voiceType: left ? VOICE_COMMAND_TYPES.STEER_LEFT : VOICE_COMMAND_TYPES.STEER_RIGHT,
      direction: left ? 'LEFT' : 'RIGHT', angleDeg: left ? -magnitude : magnitude,
      basicPwmCommand: true };   // Group B04/B05: an explicit angle is executable (bounded to the slider range downstream)
  }

  const distance = parseDistance(text);
  if (distance) {
    const speedClause = parseSpeed(text);
    if (hasSpeedPhrase(text) && !speedClause) return null;
    const speedMps = speedClause?.value ?? VOICE_DEFAULT_SPEED_MPS;
    if (!Number.isFinite(distance.distanceMeters) || distance.distanceMeters <= 0 ||
        !Number.isFinite(speedMps) || speedMps <= 0) return null;
    const result = motionResult(distance.direction, distance.distanceMeters, speedMps);
    if (speedClause) {
      result.type = 'MOVE';
      result.speed_value = speedClause.value;
      result.speed_unit = speedClause.unit;
      if (speedClause.unit === 'm/s') {
        result.explicitSpeedMps = speedClause.value;
      } else {
        result.missing_unit = 'm/s';
        result.blockers.push('SPEED_UNIT_REQUIRED');
      }
    } else {
      result.explicitSpeedMps = null;
    }
    return result;
  }

  const speed = parseSpeed(text);
  const speedUnitRe = String.raw`(?:m\/s|mét\/giây|met\/giay|mét\s+(?:trên\s+)?(?:một\s+)?giây|met\s+(?:tren\s+)?(?:mot\s+)?giay)`;
  const directionText = text
    .replace(new RegExp(String.raw`(?:với\s+)?tốc\s*độ\s+\d+(?:\.\d+)?\s*${speedUnitRe}?`, 'u'), '')
    .replace(new RegExp(String.raw`\b\d+(?:\.\d+)?\s*${speedUnitRe}`, 'u'), '')
    .trim();
  if (/^(?:xe\s+)?(?:tiến(?:\s+lên)?|chạy(?:\s+tới|\s+thẳng)?|đi(?:\s+tới|\s+thẳng)?)$/.test(directionText)) {
    if (speed && speed.unit !== 'm/s' && speed.unit !== 'unspecified') return null;
    const result = motionResult('FORWARD', null, speed?.value ?? VOICE_DEFAULT_SPEED_MPS);
    if (speed?.unit === 'm/s') result.explicitSpeedMps = speed.value;
    result.basicPwmCommand = /^(tiến|tiến lên|xe tiến|chạy|đi)$/.test(text);
    if (speed?.unit === 'unspecified') { result.speed_unit = 'unspecified'; result.missing_unit = 'm/s'; result.blockers.push('SPEED_UNIT_REQUIRED'); }
    return result;
  }
  if (/^(?:xe\s+)?(?:lùi(?:\s+(?:lại|xe|về\s+sau))?|chạy\s+lùi|đi\s+lùi)$/.test(directionText)) {
    if (speed && speed.unit !== 'm/s' && speed.unit !== 'unspecified') return null;
    const result = motionResult('REVERSE', null, speed?.value ?? VOICE_DEFAULT_SPEED_MPS);
    if (speed?.unit === 'm/s') result.explicitSpeedMps = speed.value;
    result.basicPwmCommand = /^(lùi|lùi lại|lùi xe|xe lùi|chạy lùi|đi lùi)$/.test(text);
    if (speed?.unit === 'unspecified') { result.speed_unit = 'unspecified'; result.missing_unit = 'm/s'; result.blockers.push('SPEED_UNIT_REQUIRED'); }
    return result;
  }

  // A speed clause without direction may update a preview target only.
  // A speed clause with a leftover direction word (e.g. a contradictory second direction) is ambiguous -> reject; carrier verbs (đặt, chạy với) are fine.
  if (speed && speed.unit === 'm/s' && !/(?:^|\s)(?:tiến|lùi|rẽ|quẹo)(?:\s|$)/u.test(directionText) && Number.isFinite(speed.value) && speed.value > 0) return {
    type: 'SET_SPEED', voiceType: VOICE_COMMAND_TYPES.SPEED_SET, value: speed.value,
    unit: 'm/s', requestedSpeedMps: speed.value, previewOnly: true, liveAdjust: true,
    blockers: motionBlockers('FORWARD', null, speed.value)
  };

  // Reject contradictory directions or recognized motion with unsupported parameters.
  const forward = /(?:^|\s)(tiến|chạy tới|chạy thẳng|đi tới|đi thẳng)(?:\s|$)/.test(text);
  const reverse = /(?:^|\s)(lùi|chạy lùi|đi lùi)(?:\s|$)/.test(text);
  if (forward && reverse) return null;
  return null;
}

/** Combined movement+steering: supports forward & reverse, PWM, PI velocity, distance, and natural Vietnamese phrasing. */
export function parseCombinedMoveSteer(rawText) {
  if (!rawText || typeof rawText !== 'string' || PWM_INTENT_RE.test(normalizeWords(rawText))) return null;
  const loweredRaw = rawText.normalize('NFC').toLocaleLowerCase('vi-VN').replace(/[,;:.!?…]+/g, ' ').replace(/\s+/g, ' ').trim();
  if (utteranceNegated(loweredRaw)) return null;
  let norm = normalizeText(rawText);
  if (!norm) return null;
  // Conservative V6.3 ASR homophone fixes in combined utterances
  norm = norm
    .replace(/(?:^|\s)(?:rẻ|dẽ)\s+(trái|phải)(?=\s|$)/gu, (m, dir) => `${m.startsWith(' ') ? ' ' : ''}rẽ ${dir}`)
    .replace(/(tốc\s*độ\s+\d+(?:\.\d+)?)\s+(?:mấy|máy)\s+trên\s+(?:giây|dây|giấy|mây)(?=\s|$)/gu, '$1 mét trên giây')
    .replace(/(tốc\s*độ\s+\d+(?:\.\d+)?)\s+mấy\s+chị\s+giày(?=\s|$)/gu, '$1 mét trên giây')
    .replace(/(tốc\s*độ\s+\d+(?:\.\d+)?)\s+mét\s+trên\s+(?:dây|giấy)(?=\s|$)/gu, '$1 mét trên giây');
  if (utteranceNegated(norm)) return null;
  // "chạy thẳng" = FORWARD + CENTER steering (user requirement). Only the complete utterance, optionally with a leading
  // address/filler and a trailing particle; a distance ("chạy thẳng 2 mét") stays a distance command (handled elsewhere).
  if (/^(?:(?:cho\s+)?xe\s+(?:ơi\s+)?|nào\s+|rồi\s+)?chạy\s+thẳng(?:\s+(?:đi|nào|nhé))?$/u.test(norm))
    return { type: 'MOVE_AND_STEER', direction: 'FORWARD', angleDeg: 0, basicPwmCommand: true, steeringDirection: 'CENTER', voiceType: 'VOICE_MOVE_AND_STEER' };

  // Explicit movement verbs (both forward and reverse). Bare "đi"/"chạy" is NOT a direction alone.
  const fwdRe = /(?:^|\s)(?:tiến(?:\s+(?:lên|tới|về\s+phía\s+trước))?|(?:chạy|đi)\s+(?:tiến|tới|lên|(?:về\s+)?phía\s+trước|về\s+trước))(?=\s|$)/u;
  const revRe = /(?:^|\s)(?:lùi(?:\s+(?:lại|xe(?:\s+(?:lại|về\s+sau))?|(?:về\s+)?(?:phía\s+)?sau|xuống))?|(?:chạy|đi)\s+(?:lùi|(?:về\s+)?phía\s+sau))(?=\s|$)/u;
  const hasForward = fwdRe.test(norm);
  const hasReverse = revRe.test(norm);
  if (!hasForward && !hasReverse) return null;
  if (hasForward && hasReverse) return null;

  // Steering clause: left, right, or center ("thẳng lái" / "đi thẳng" / "trả lái").
  // Reject conflicting left + right in the same utterance.
  const steerSideRe = /(?:(?:đánh|bẻ)\s+lái(?:\s+(?:sang|qua))?|(?:rẽ|quẹo|cua)(?:\s+(?:sang|qua))?|sang|qua)\s+(trái|phải)(?:\s+(\d+(?:[.,]\d+)?)\s*(?:độ|do))?/gu;
  const sideMatches = [...norm.matchAll(steerSideRe)];
  const centerRe = /(?:^|\s)(?:thẳng\s+lái|lái\s+thẳng|trả\s+lái(?:\s+về\s+(?:tâm|giữa|thẳng))?|về\s+(?:tâm|trung\s+tâm)|đi\s+thẳng)(?=\s|$)/u;
  const hasCenter = centerRe.test(norm);
  if (sideMatches.length === 0 && !hasCenter) return null;
  if (sideMatches.length > 0 && hasCenter) return null;

  let angleDeg = 0;
  let steeringDirection = 'CENTER';
  if (sideMatches.length > 0) {
    const dirs = new Set(sideMatches.map(m => m[1]));
    if (dirs.size > 1) return null; // conflicting left + right
    const sm = sideMatches[0];
    const left = sm[1] === 'trái';
    const magnitude = sm[2] != null ? Number(sm[2].replace(',', '.')) : VOICE_DEFAULT_STEERING_ANGLE_DEG;
    if (!Number.isFinite(magnitude) || magnitude <= 0 || magnitude > 45) return null;
    angleDeg = left ? -magnitude : magnitude;
    steeringDirection = left ? 'LEFT' : 'RIGHT';
  }

  // Extract optional explicit velocity and optional distance from the same utterance.
  const speedClause = parseSpeed(norm);
  if (hasSpeedPhrase(norm) && !speedClause) return null;
  if (speedClause && speedClause.unit !== 'm/s') return null;

  const strippedForDist = norm
    .replace(steerSideRe, ' ')
    .replace(centerRe, ' ')
    .replace(/\s+/g, ' ')
    .trim();
  const distClause = parseDistance(strippedForDist);
  const direction = hasForward ? 'FORWARD' : 'REVERSE';
  const result = {
    type: 'MOVE_AND_STEER',
    direction,
    angleDeg,
    basicPwmCommand: speedClause == null,
    steeringDirection,
    voiceType: 'VOICE_MOVE_AND_STEER'
  };
  if (distClause) {
    if (!Number.isFinite(distClause.distanceMeters) || distClause.distanceMeters <= 0) return null;
    result.distanceMeters = distClause.distanceMeters;
    result.distance_m = distClause.distanceMeters;
  }
  if (speedClause) {
    result.explicitSpeedMps = speedClause.value;
    result.requestedSpeedMps = speedClause.value;
    result.speed_mps = speedClause.value;
    result.speed_value = speedClause.value;
    result.speed_unit = 'm/s';
  }
  return result;
}

/**
 * Speech result parser shares the deterministic grammar; actuation is separately gated.
 * v5: exact/parameterised grammar first (keeps distance/speed parameters intact); only if that yields nothing,
 * extract an unambiguous Group A command embedded in a longer utterance.
 */
export function parseVietnameseControlCommand(rawText) {
  const words = normalizeWords(rawText);
  if (PWM_INTENT_RE.test(words)) return parseAbsolutePwm(rawText, words);
  const combined = parseCombinedMoveSteer(rawText);
  if (combined) return combined;
  const exact = parseVietnameseCommand(rawText);
  if (exact) return exact;
  const extracted = extractGroupACommand(rawText);
  if (extracted) extracted.extractedFromLongerUtterance = true;
  return extracted;
}
