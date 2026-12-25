import { Copy, ExternalLink, Network, RotateCcw, Send, Square, Trash2, X } from "lucide-react";
import { useCallback, useEffect, useRef, useState, type FormEvent, type KeyboardEvent } from "react";
import { MathText } from "../Formula";
import type { GroundedLink, LabGroundingSummary, LabPageId } from "../lab/labChatContext";
import { usePath, visit } from "../route";
import { postChatStream } from "../tutor/client";
import type { ChatHistoryTurn } from "../tutor/types";
import { clearThread, loadThread, saveThread, type StoredMessage } from "./storage";

type LabMessage = StoredMessage & {
  id: string;
  pending?: boolean;
};

const STARTERS_BY_PAGE: Record<LabPageId, string[]> = {
  lab: [
    "Compare Falcon 9 booster B1067 reuse history against Starship Flight 1–16 reliability growth.",
    "Why do ASDS booster returns show higher entry loads than RTLS returns?",
    "How do COPV failures link to Falcon 9 CRS-7 and NASA qualification standards?",
  ],
  fleet: [
    "Why does B1067 accumulate higher fatigue on ASDS returns than RTLS returns?",
    "How do Fleet Health Weibull wear-out curves relate to Demonstrated Reliability Crow-AMSAA growth?",
    "Which Falcon 9 boosters lead fleet reuse and what load proxies drive cumulative fatigue?",
  ],
  failures: [
    "Trace the link from Carbon-Epoxy COPV to Falcon 9 CRS-7, AMOS-6, and NASA-STD-5019A.",
    "What caused Ariane 501 and Mariner 1, and how do those relate to GNC fault-tree events?",
    "Compare Starship Flight 2, Flight 7, and Flight 8 root causes and propulsion links.",
  ],
  systems: [
    "Which propulsion failure modes have the highest DFMEA RPN and real flight mishap history?",
    "Why is TPS heat-shield tile loss the highest RPN item and an order-1 cut in the fault tree?",
    "How does Inconel 718 connect to turbopump and preburner fault events and NASA-STD-5012?",
  ],
  demrel: [
    "Compare Crow-AMSAA reliability growth across Falcon 9, Starship, and Electron.",
    "Why does 99% reliability at 90% confidence require 230 zero-failure tests?",
    "How do NASA-STD-5012 and SMC-S-016 connect to propulsion hot-fire qualification?",
  ],
  materials: [
    "How does Inconel 718 connect to turbopump fault-tree events, DFMEA risk, and NASA-STD-5012?",
    "Compare 304L stainless steel for Starship tanks vs Al-Li 2195 for Falcon 9 tanks under NASA-STD-5001B.",
    "How does Carbon-Epoxy COPV link to CRS-7, AMOS-6, and NASA-STD-5019A?",
  ],
  graph: [
    "Trace the shortest cross-domain link from COPV to Falcon 9 CRS-7 and NASA-STD-5019A.",
    "Connect Inconel 718 to Starship Flight 7/8, propulsion DFMEA risk, and qualification standards.",
    "What makes Falcon 9 and Cape Canaveral the top cross-domain bridges in the network?",
  ],
};

const PAGE_LABELS: Record<LabPageId, string> = {
  lab: "Flight Records",
  fleet: "Fleet Health",
  failures: "Failure Atlas",
  systems: "Fault Tree & DFMEA",
  demrel: "DemRel",
  materials: "Materials",
  graph: "Reliability Graph",
};

function nextId(): string {
  return `${Date.now()}-${Math.random().toString(36).slice(2, 8)}`;
}

function toStored(messages: LabMessage[]): StoredMessage[] {
  return messages
    .filter((item) => item.role === "user" || (item.text.trim() && !item.pending))
    .map(({ role, text, failed, grounded, links }) => ({ role, text, failed, grounded, links }));
}

function toHistory(messages: LabMessage[]): ChatHistoryTurn[] {
  return messages
    .filter((item) => !item.pending && !item.failed && item.text.trim().length > 0)
    .slice(-6)
    .map(({ role, text }) => ({ role, text }));
}

export function LabChatDock({
  open,
  onClose,
  page,
}: {
  open: boolean;
  onClose: () => void;
  page: LabPageId;
}) {
  const path = usePath();
  const [draft, setDraft] = useState("");
  const [messages, setMessages] = useState<LabMessage[]>([]);
  const [sending, setSending] = useState(false);
  const [liveText, setLiveText] = useState("");

  const thread = useRef<HTMLDivElement>(null);
  const panel = useRef<HTMLElement>(null);
  const composer = useRef<HTMLTextAreaElement>(null);
  const abortRef = useRef<AbortController | null>(null);
  const wasOpen = useRef(false);

  useEffect(() => {
    setMessages(loadThread(path).map((item) => ({ ...item, id: nextId() })));
  }, [path]);

  useEffect(() => {
    saveThread(path, toStored(messages));
  }, [messages, path]);

  useEffect(() => {
    const box = thread.current;
    if (box) box.scrollTop = box.scrollHeight;
  }, [messages, open, liveText]);

  useEffect(() => {
    if (open) {
      wasOpen.current = true;
      const frame = window.requestAnimationFrame(() => {
        composer.current?.focus({ preventScroll: true });
      });
      return () => window.cancelAnimationFrame(frame);
    }
    if (!wasOpen.current) return;
    wasOpen.current = false;
    document.querySelector<HTMLElement>("[data-ask-toggle]")?.focus({ preventScroll: true });
  }, [open]);

  useEffect(() => {
    if (!open) return;
    const onKey = (event: globalThis.KeyboardEvent) => {
      if (event.key === "Escape") onClose();
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [open, onClose]);

  useEffect(() => {
    if (!open) return;
    const onPointerDown = (event: PointerEvent) => {
      const target = event.target;
      if (!(target instanceof Node)) return;
      if (panel.current?.contains(target)) return;
      if (target instanceof Element && target.closest("[data-ask-toggle]")) return;
      onClose();
    };
    document.addEventListener("pointerdown", onPointerDown);
    return () => document.removeEventListener("pointerdown", onPointerDown);
  }, [open, onClose]);

  useEffect(() => () => abortRef.current?.abort(), []);

  const stopStream = useCallback(() => {
    abortRef.current?.abort();
    abortRef.current = null;
  }, []);

  const runTurn = useCallback(
    async (rawText: string) => {
      const text = rawText.trim();
      if (!text || sending) return;
      const history = toHistory(messages);
      const userMsg: LabMessage = { id: nextId(), role: "user", text };
      const assistantId = nextId();
      const pendingMsg: LabMessage = { id: assistantId, role: "assistant", text: "", pending: true };
      setMessages((prev) => [...prev, userMsg, pendingMsg]);
      setDraft("");
      setSending(true);
      setLiveText("Icarus is searching the Launch Reliability Graph and Lab datasets.");

      const controller = new AbortController();
      abortRef.current = controller;

      try {
        const reply = await postChatStream(
          { mode: "lab", page, text, history },
          (partial) => {
            setMessages((prev) =>
              prev.map((item) => (item.id === assistantId ? { ...item, text: partial } : item)),
            );
          },
          controller.signal,
        );
        setMessages((prev) =>
          prev.map((item) =>
            item.id === assistantId
              ? {
                  ...item,
                  text: reply.text,
                  pending: false,
                  grounded: reply.grounded,
                  links: reply.links,
                }
              : item,
          ),
        );
        setLiveText("Reply ready.");
      } catch (error) {
        if (error instanceof DOMException && error.name === "AbortError") {
          setMessages((prev) =>
            prev.map((item) =>
              item.id === assistantId
                ? { ...item, pending: false, text: item.text || "Stopped." }
                : item,
            ),
          );
        } else {
          const message = error instanceof Error ? error.message : "Icarus could not answer right now.";
          setMessages((prev) =>
            prev.map((item) =>
              item.id === assistantId ? { ...item, pending: false, failed: true, text: message } : item,
            ),
          );
          setLiveText(message);
        }
      } finally {
        abortRef.current = null;
        setSending(false);
      }
    },
    [messages, page, sending],
  );

  function onSubmit(event: FormEvent) {
    event.preventDefault();
    void runTurn(draft);
  }

  function onComposerKey(event: KeyboardEvent<HTMLTextAreaElement>) {
    if (event.key === "Enter" && !event.shiftKey) {
      event.preventDefault();
      void runTurn(draft);
    }
  }

  function resetChat() {
    stopStream();
    clearThread(path);
    setMessages([]);
  }

  async function copyText(text: string) {
    try {
      await navigator.clipboard.writeText(text);
    } catch {
      // Clipboard unavailable
    }
  }

  function renderGroundedStrip(grounded?: LabGroundingSummary) {
    if (!grounded || grounded.dimensions.length === 0) return null;
    return (
      <div className="mt-2 flex flex-wrap items-center gap-1.5 border-t border-[rgba(245,245,245,0.08)] pt-2">
        <span className="inline-flex items-center gap-1 font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">
          <Network size={11} aria-hidden="true" />
          Grounded
        </span>
        {grounded.dimensions.map((dim) => (
          <span
            key={dim}
            className="rounded-full border border-[rgba(92,184,228,0.28)] bg-[rgba(92,184,228,0.1)] px-2 py-0.5 font-mono text-[10px] text-[#bfe3f7]"
          >
            {dim}
          </span>
        ))}
        {grounded.shortestPaths > 0 ? (
          <span className="font-mono text-[10px] text-[#34d399]">
            {grounded.shortestPaths} graph {grounded.shortestPaths === 1 ? "path" : "paths"}
          </span>
        ) : null}
      </div>
    );
  }

  function renderLinks(links?: GroundedLink[]) {
    if (!links || links.length === 0) return null;
    return (
      <div className="chat-chips mt-1.5">
        {links.map((link) =>
          link.href.startsWith("/") ? (
            <button
              key={`${link.href}-${link.label}`}
              type="button"
              className="chat-chip"
              onClick={() => {
                visit(link.href);
                onClose();
              }}
            >
              {link.label}
            </button>
          ) : (
            <a
              key={`${link.href}-${link.label}`}
              href={link.href}
              target="_blank"
              rel="noopener noreferrer"
              className="chat-chip inline-flex items-center gap-1 no-underline"
            >
              <span>{link.label}</span>
              <ExternalLink size={10} aria-hidden="true" />
            </a>
          ),
        )}
      </div>
    );
  }

  const starters = STARTERS_BY_PAGE[page];

  if (!open) return null;

  return (
    <aside
      ref={panel}
      className="fixed bottom-0 right-0 top-[var(--bar-h,48px)] z-[70] flex w-[min(450px,100vw)] flex-col border-l border-[rgba(245,245,245,0.14)] bg-[rgba(12,15,21,0.96)] shadow-[-24px_0_64px_rgba(0,0,0,0.65)] backdrop-blur-[18px]"
      aria-label="Icarus Lab assistant"
      role="dialog"
    >
      <header className="flex items-center justify-between gap-2 border-b border-[rgba(245,245,245,0.11)] px-4 py-3">
        <div className="flex min-w-0 items-center gap-2.5">
          <span
            className="inline-flex h-7 w-7 shrink-0 items-center justify-center rounded-lg border border-[rgba(92,184,228,0.28)] bg-[rgba(92,184,228,0.1)] text-[#7dd3fc]"
            aria-hidden="true"
          >
            <Network size={15} />
          </span>
          <div className="min-w-0">
            <h2 className="m-0 text-[14px] font-semibold leading-tight text-[#f5f5f5]">Ask Icarus · Lab</h2>
            <p className="m-0 mt-0.5 truncate font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">
              {PAGE_LABELS[page]} · Graph & Lab data
            </p>
          </div>
        </div>
        <div className="flex items-center gap-1.5">
          {messages.length > 0 ? (
            <button
              type="button"
              className="inline-flex h-7 w-7 items-center justify-center rounded-md border border-[rgba(245,245,245,0.12)] bg-transparent text-[#94a3b8] hover:border-[rgba(245,245,245,0.28)] hover:text-[#f5f5f5]"
              aria-label="Clear chat"
              title="Clear chat"
              onClick={resetChat}
            >
              <Trash2 size={13} />
            </button>
          ) : null}
          <button
            type="button"
            className="inline-flex h-7 w-7 items-center justify-center rounded-md border border-[rgba(245,245,245,0.12)] bg-transparent text-[#94a3b8] hover:border-[rgba(245,245,245,0.28)] hover:text-[#f5f5f5]"
            aria-label="Close Ask drawer"
            title="Close (Esc)"
            onClick={onClose}
          >
            <X size={14} />
          </button>
        </div>
      </header>

      <div
        ref={thread}
        className="flex min-h-0 flex-1 flex-col gap-3 overflow-y-auto overscroll-contain px-4 py-3"
      >
        {messages.length === 0 ? (
          <div className="flex flex-col gap-3 py-2">
            <p className="m-0 text-[13px] leading-relaxed text-[#cbd5e1]">
              Ask questions that span the Launch Reliability Graph, DFMEA, Fault Tree, Rocket Materials, Fleet Health,
              DemRel, and 82 verified mishap reports.
            </p>
            <div className="flex flex-col gap-1.5">
              <p className="m-0 font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">
                Suggested for {PAGE_LABELS[page]}
              </p>
              {starters.map((prompt) => (
                <button
                  key={prompt}
                  type="button"
                  className="rounded-lg border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-3 py-2 text-left text-[12.5px] leading-snug text-[#e2e8f0] transition-colors hover:border-[rgba(92,184,228,0.45)] hover:bg-[rgba(92,184,228,0.1)]"
                  onClick={() => void runTurn(prompt)}
                >
                  {prompt}
                </button>
              ))}
            </div>
          </div>
        ) : null}

        {messages.map((message) => (
          <article className={`chat-turn is-${message.role}`} key={message.id}>
            <p className="chat-label">{message.role === "user" ? "You" : "Icarus"}</p>
            <div className="chat-bubble">
              {message.pending && message.text === "" ? (
                <p className="chat-thinking">
                  Traversing graph<span className="chat-dots" aria-hidden="true" />
                </p>
              ) : (
                <p className="prose whitespace-pre-wrap">
                  <MathText text={message.text} streaming={Boolean(message.pending)} />
                </p>
              )}
              {message.role === "assistant" && !message.pending ? renderGroundedStrip(message.grounded) : null}
              {message.role === "assistant" && message.text && !message.pending ? (
                <div className="chat-bubble-tools">
                  <button
                    type="button"
                    className="chat-tool"
                    aria-label="Copy reply"
                    onClick={() => void copyText(message.text)}
                  >
                    <Copy size={13} strokeWidth={1.75} />
                  </button>
                  {message.failed ? (
                    <button
                      type="button"
                      className="chat-tool"
                      onClick={() => {
                        const index = messages.findIndex((item) => item.id === message.id);
                        for (let j = index - 1; j >= 0; j -= 1) {
                          if (messages[j].role === "user") {
                            void runTurn(messages[j].text);
                            break;
                          }
                        }
                      }}
                    >
                      <RotateCcw size={13} strokeWidth={1.75} />
                      Retry
                    </button>
                  ) : null}
                </div>
              ) : null}
            </div>
            {message.role === "assistant" && !message.pending ? renderLinks(message.links) : null}
          </article>
        ))}
      </div>

      <p className="sr-only" aria-live="polite" aria-atomic="true">
        {liveText}
      </p>

      <form className="composer border-t border-[rgba(245,245,245,0.11)] p-3" onSubmit={onSubmit}>
        <label className="composer-field">
          <span className="field field-textarea">
            <textarea
              ref={composer}
              rows={2}
              value={draft}
              onChange={(event) => setDraft(event.target.value)}
              onKeyDown={onComposerKey}
              aria-label="Ask a reliability question"
              disabled={sending}
              placeholder="Ask across graph, DFMEA, materials, fleet, or mishaps…"
            />
          </span>
        </label>
        {sending ? (
          <button type="button" className="composer-send" aria-label="Stop" onClick={stopStream}>
            <Square size={14} strokeWidth={1.75} fill="currentColor" />
          </button>
        ) : (
          <button type="submit" className="composer-send" aria-label="Send" disabled={draft.trim() === ""}>
            <Send size={15} strokeWidth={1.75} />
          </button>
        )}
      </form>
    </aside>
  );
}
