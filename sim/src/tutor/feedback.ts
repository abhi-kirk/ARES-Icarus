// A note from the page. The Worker stores the row. The site does not show it again.

export type FeedbackNote = {
  note: string;
  email: string | null;
  path: string;
};

const EMAIL = /^[^\s@]+@[^\s@]+\.[^\s@]+$/;

export function readFeedback(value: unknown): FeedbackNote | null {
  if (typeof value !== "object" || value === null || Array.isArray(value)) return null;
  const row = value as { note?: unknown; email?: unknown; path?: unknown };
  if (typeof row.note !== "string") return null;
  const note = row.note.trim();
  if (note.length === 0 || note.length > 2000) return null;

  let email: string | null = null;
  if (typeof row.email === "string" && row.email.trim() !== "") {
    email = row.email.trim();
    if (email.length > 200 || !EMAIL.test(email)) return null;
  } else if (row.email != null && row.email !== "") {
    return null;
  }

  if (typeof row.path !== "string") return null;
  const path = row.path.trim();
  if (path.length === 0 || path.length > 300 || !path.startsWith("/") || path.includes("\\") || /[\u0000-\u001f]/.test(path)) {
    return null;
  }
  return { note, email, path };
}
