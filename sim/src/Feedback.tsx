import { useEffect, useId, useRef, useState, type FormEvent } from "react";
import { usePath } from "./route";
import { postFeedback } from "./tutor/client";

export function Feedback() {
  const path = usePath();
  const panelId = useId();
  const root = useRef<HTMLDivElement>(null);
  const noteRef = useRef<HTMLTextAreaElement>(null);
  const [open, setOpen] = useState(false);
  const [note, setNote] = useState("");
  const [email, setEmail] = useState("");
  const [sending, setSending] = useState(false);
  const [message, setMessage] = useState("");

  useEffect(() => {
    if (!open) return;
    noteRef.current?.focus();
    const onKey = (event: KeyboardEvent) => {
      if (event.key === "Escape") setOpen(false);
    };
    const onPointer = (event: PointerEvent) => {
      if (!root.current?.contains(event.target as Node)) setOpen(false);
    };
    document.addEventListener("keydown", onKey);
    document.addEventListener("pointerdown", onPointer);
    return () => {
      document.removeEventListener("keydown", onKey);
      document.removeEventListener("pointerdown", onPointer);
    };
  }, [open]);

  async function submit(event: FormEvent) {
    event.preventDefault();
    const text = note.trim();
    if (text === "" || sending) return;
    setSending(true);
    setMessage("");
    try {
      await postFeedback({ note: text, email: email.trim(), path });
      setNote("");
      setEmail("");
      setMessage("Sent. Thank you.");
    } catch (err) {
      setMessage(err instanceof Error ? err.message : "The note did not send. Try again.");
    } finally {
      setSending(false);
    }
  }

  return (
    <div className="feedback" ref={root}>
      <button type="button" className="feedback-open" aria-expanded={open} aria-controls={panelId} onClick={() => setOpen((value) => !value)}>
        Feedback
      </button>
      {open ? (
        <form id={panelId} className="feedback-panel" role="dialog" aria-label="Feedback" onSubmit={submit}>
          <p className="feedback-where">{path}</p>
          <label>
            Note
            <textarea
              ref={noteRef}
              value={note}
              maxLength={2000}
              required
              rows={4}
              placeholder="What should change?"
              onChange={(event) => setNote(event.target.value)}
            />
          </label>
          <label>
            Email, if you want a reply
            <input type="email" value={email} maxLength={200} autoComplete="email" onChange={(event) => setEmail(event.target.value)} />
          </label>
          <div className="feedback-actions">
            <button type="submit" className="feedback-send" disabled={sending || note.trim() === ""}>
              {sending ? "Sending" : "Send"}
            </button>
            {message ? <p className="feedback-message">{message}</p> : null}
          </div>
        </form>
      ) : null}
    </div>
  );
}
