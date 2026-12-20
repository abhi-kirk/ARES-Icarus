import * as Tabs from "@radix-ui/react-tabs";
import { Check, RefreshCw } from "lucide-react";
import { useEffect, useRef, useState, type FormEvent } from "react";
import { MathText } from "../Formula";
import { cachedPrompt, rememberPrompt } from "./cache";
import { seedPrompt } from "./seeds";
import { postJson } from "../tutor/client";
import { LEVELS, type LevelId } from "../tutor/levels";
import type { GradeResponse, GradeVerdict, QuestionResponse } from "../tutor/types";
import type { LessonContext } from "../lessonContext";

function verdictClass(verdict: GradeVerdict): string {
  if (verdict === "right") return "is-right";
  if (verdict === "partial") return "is-partial";
  return "is-wrong";
}

function verdictLabel(verdict: GradeVerdict): string {
  if (verdict === "right") return "Right.";
  if (verdict === "partial") return "Partly.";
  return "Not quite.";
}

type Slot = {
  prompt: string;
  draft: string;
  grade: GradeResponse | null;
  error: string;
  busy: "question" | "grade" | "";
};

const EMPTY: Slot = { prompt: "", draft: "", grade: null, error: "", busy: "" };

export function QaCard({
  cacheKey,
  context,
  levels,
  onPrompt,
}: {
  cacheKey: string;
  context: LessonContext;
  levels?: LevelId[];
  onPrompt: (prompt: string) => void;
}) {
  const offered = levels && levels.length > 0 ? levels : LEVELS.map((item) => item.id);
  const shown = LEVELS.filter((item) => offered.includes(item.id));
  const [level, setLevel] = useState<LevelId>(shown[0]?.id ?? "beginner");
  const [slots, setSlots] = useState<Record<LevelId, Slot>>(() => {
    const next = {
      beginner: { ...EMPTY },
      intermediate: { ...EMPTY },
      advanced: { ...EMPTY },
    };
    for (const item of shown) {
      const stored = cachedPrompt(cacheKey, item.id);
      const prompt = stored || seedPrompt(context.sceneId, context.block?.id, item.id);
      if (prompt) next[item.id] = { ...EMPTY, prompt };
    }
    return next;
  });
  const contextRef = useRef(context);
  const tickets = useRef<Record<LevelId, number>>({ beginner: 0, intermediate: 0, advanced: 0 });
  contextRef.current = context;
  const current = slots[level];

  const tell = useRef(onPrompt);
  tell.current = onPrompt;
  const asked = useRef(false);

  useEffect(() => {
    tell.current(current.prompt);
  }, [current.prompt]);

  useEffect(() => {
    if (asked.current) return;
    asked.current = true;
    for (const item of shown) {
      if (cachedPrompt(cacheKey, item.id)) continue;
      const seeded = seedPrompt(contextRef.current.sceneId, contextRef.current.block?.id, item.id);
      if (seeded) continue;
      void load(item.id, "");
    }
    // All three questions load together. A tab only shows the one already stored.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  function patch(id: LevelId, next: Partial<Slot>) {
    setSlots((prev) => ({ ...prev, [id]: { ...prev[id], ...next } }));
  }

  async function load(id: LevelId, previous: string) {
    const ticket = tickets.current[id] + 1;
    tickets.current[id] = ticket;
    // Clear the typed answer as soon as refresh starts so the old text never sticks.
    patch(id, { busy: "question", error: "", grade: null, prompt: previous, draft: "" });
    try {
      const data = await postJson<QuestionResponse>("/api/tutor", {
        op: "question",
        level: id,
        context: contextRef.current,
        previous,
      });
      if (tickets.current[id] !== ticket) return;
      rememberPrompt(cacheKey, id, data.prompt);
      patch(id, { busy: "", prompt: data.prompt, draft: "", grade: null, error: "" });
    } catch (error) {
      if (tickets.current[id] !== ticket) return;
      const message = error instanceof Error ? error.message : "Grok did not answer. Try again.";
      patch(id, { busy: "", error: message });
    }
  }

  async function check(event: FormEvent) {
    event.preventDefault();
    const answer = current.draft.trim();
    if (!answer || !current.prompt || current.busy) return;
    const id = level;
    patch(id, { busy: "grade", error: "", grade: null });
    try {
      const data = await postJson<GradeResponse>("/api/tutor", {
        op: "grade",
        level: id,
        context: contextRef.current,
        question: current.prompt,
        answer,
      });
      patch(id, { busy: "", grade: data });
    } catch (error) {
      const message = error instanceof Error ? error.message : "Grok did not answer. Try again.";
      patch(id, { busy: "", error: message });
    }
  }

  return (
    <section className="qa" aria-label="Icarus Q&A">
      <Tabs.Root value={level} onValueChange={(value) => setLevel(value as LevelId)}>
        <div className="qa-head">
          <p className="meta qa-title">Icarus Q&A</p>
          <button
            type="button"
            className="qa-refresh"
            aria-label={`New ${LEVELS.find((item) => item.id === level)?.label ?? ""} question`}
            disabled={current.busy === "question"}
            onClick={() => void load(level, current.prompt)}
          >
            <RefreshCw size={14} className={current.busy === "question" ? "spin" : undefined} />
          </button>
        </div>
        {shown.length > 1 ? (
          <div className="qa-bar">
            <Tabs.List className="qa-tabs" aria-label="Difficulty">
              {shown.map((item) => (
                <Tabs.Trigger className="qa-trigger" value={item.id} key={item.id}>
                  {item.label}
                </Tabs.Trigger>
              ))}
            </Tabs.List>
          </div>
        ) : null}
        <Tabs.Content value={level} className={shown.length > 1 ? "qa-body is-multi" : "qa-body"}>
          {current.busy === "question" && !current.prompt ? <p className="qa-wait">Writing a question.</p> : null}
          {current.prompt ? (
            <form onSubmit={(event) => void check(event)}>
              <p className="prompt prose">
                <MathText text={current.prompt} />
              </p>
              <div className="qa-answer">
                <textarea
                  rows={2}
                  value={current.draft}
                  onChange={(event) => patch(level, { draft: event.target.value })}
                  aria-label="Your answer"
                  placeholder="Your answer"
                  disabled={current.busy === "grade"}
                />
                <button type="submit" disabled={current.busy === "grade" || current.draft.trim() === ""}>
                  {current.busy === "grade" ? "Checking" : "Check"}
                </button>
              </div>
            </form>
          ) : null}
          {current.grade ? (
            <div className={`verdict ${verdictClass(current.grade.verdict)}`}>
              <p className="verdict-mark">
                {current.grade.verdict === "right" ? (
                  <span className="check" aria-hidden="true">
                    <Check size={15} strokeWidth={2.75} />
                  </span>
                ) : null}
                {verdictLabel(current.grade.verdict)}
              </p>
              <p className="prose">
                <MathText text={current.grade.note} />
              </p>
            </div>
          ) : null}
          {current.error ? <p className="qa-error">{current.error}</p> : null}
        </Tabs.Content>
      </Tabs.Root>
    </section>
  );
}
