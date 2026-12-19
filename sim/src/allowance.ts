// Caps for Ask, questions, and landings. Change a number here.
// The session cookie, the Worker, and the page all read this file.

export const allowance = {
  // One browser keeps the same counts until this cookie expires.
  sessionMs: 60 * 60 * 1000,

  // The browser id that groups landings. Chrome keeps a cookie at most this long.
  browserMs: 400 * 24 * 60 * 60 * 1000,

  // One browser, inside that window.
  perBrowser: {
    asks: 20,
    questions: 40,
    landings: 8,
    feedback: 8,
  },

  // One network address, for a cafe or a school sharing a connection.
  perNetwork: {
    asks: 60,
    questions: 120,
    landings: 24,
    feedback: 24,
  },

  // Asks plus questions for the whole site, one UTC day. Landings do not count.
  grokCallsPerDay: 300,

  // Engines the flight machine runs at once. Keep ICARUS_POOL in the listener the same.
  landingPool: 2,

  // Landings that may wait when every engine is busy. Keep ICARUS_QUEUE the same.
  landingQueue: 20,

  // Pool plus queue. A landing past this count is refused.
  landingsAtOnce: 22,

  // How long a landing may sit in the queue before the machine gives up.
  landingQueueMs: 60 * 1000,

  // A hold ends when its stream closes. This covers the queue wait and the engine cap.
  landingLockMs: 4 * 60 * 1000,

  bodyBytes: {
    session: 4_096,
    ask: 48_000,
    landing: 64_000,
    feedback: 4_096,
  },
} as const;

export const allowanceCopy = {
  askResting: "Ask is resting. Try again in a little while.",
  burnBusy: "The burn is busy. Try again in a little while.",
  feedbackResting: "Feedback is resting. Try again in a little while.",
  feedbackClosed: "Feedback is not open yet.",
  feedbackFailed: "The note did not send. Try again.",
} as const;
