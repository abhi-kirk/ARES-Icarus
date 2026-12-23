import type { Thread } from "./types";

export function plain(title: string, focus: string[], paragraphs: string[]): Thread {
  return {
    id: "eli5",
    title,
    focus,
    levels: ["beginner"],
    segments: paragraphs.map((text) => ({ kind: "look", text })),
  };
}
