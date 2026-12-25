import { ArrowUpRight, Copy, ExternalLink, Network, RotateCcw, Send, Square, Trash2, X } from "lucide-react";
import { useCallback, useEffect, useRef, useState, type FormEvent, type KeyboardEvent } from "react";
import { MathText } from "../Formula";
import type { GroundedLink, LabGroundingSummary, LabPageId } from "../lab/labChatContext";
import { InfoTip } from "../lab/ui";
import { usePath, visit } from "../route";
import { postChatStream } from "../tutor/client";
import type { ChatHistoryTurn } from "../tutor/types";
import { clearThread, loadThread, saveThread, type StoredMessage } from "./storage";

type LabMessage = StoredMessage & {
  id: string;
  pending?: boolean;
};

type StarterItem = {
  tag: string;
  label: string;
  prompt: string;
};

const STARTERS_BY_PAGE: Record<LabPageId, StarterItem[]> = {
  lab: [
    {
      tag: "Reuse · Growth",
      label: "B1067 reuse vs Starship Flight 1–16",
      prompt: "Compare Falcon 9 booster B1067 reuse history against Starship Flight 1–16 reliability growth.",
    },
    {
      tag: "Entry Loads",
      label: "ASDS vs RTLS booster return severity",
      prompt: "Why do ASDS booster returns show higher entry loads than RTLS returns?",
    },
    {
      tag: "COPV · Standards",
      label: "COPV failures → CRS-7 & NASA standards",
      prompt: "How do COPV failures link to Falcon 9 CRS-7 and NASA qualification standards?",
    },
  ],
  fleet: [
    {
      tag: "B1067 · Fatigue",
      label: "ASDS vs RTLS entry fatigue loads",
      prompt: "Why does B1067 accumulate higher fatigue on ASDS returns than RTLS returns?",
    },
    {
      tag: "Fleet · DemRel",
      label: "Weibull wear-out vs Crow-AMSAA growth",
      prompt: "How do Fleet Health Weibull wear-out curves relate to Demonstrated Reliability Crow-AMSAA growth?",
    },
    {
      tag: "Fleet Leaders",
      label: "Top reuse boosters & load drivers",
      prompt: "Which Falcon 9 boosters lead fleet reuse and what load proxies drive cumulative fatigue?",
    },
  ],
  failures: [
    {
      tag: "COPV · Reports",
      label: "COPV → CRS-7, AMOS-6 & NASA-STD-5019A",
      prompt: "Trace the link from Carbon-Epoxy COPV to Falcon 9 CRS-7, AMOS-6, and NASA-STD-5019A.",
    },
    {
      tag: "GNC · Fault Tree",
      label: "Ariane 501 & Mariner 1 vs GNC cuts",
      prompt: "What caused Ariane 501 and Mariner 1, and how do those relate to GNC fault-tree events?",
    },
    {
      tag: "Starship",
      label: "Compare Flight 2, 7 & 8 root causes",
      prompt: "Compare Starship Flight 2, Flight 7, and Flight 8 root causes and propulsion links.",
    },
  ],
  systems: [
    {
      tag: "DFMEA · Mishaps",
      label: "Top propulsion RPNs & flight history",
      prompt: "Which propulsion failure modes have the highest DFMEA RPN and real flight mishap history?",
    },
    {
      tag: "Order-1 Cut",
      label: "Why TPS tiles lead RPN & fault risk",
      prompt: "Why is TPS heat-shield tile loss the highest RPN item and an order-1 cut in the fault tree?",
    },
    {
      tag: "Materials · Qual",
      label: "Inconel 718 → turbopumps & NASA-STD-5012",
      prompt: "How does Inconel 718 connect to turbopump and preburner fault events and NASA-STD-5012?",
    },
  ],
  demrel: [
    {
      tag: "Growth Curves",
      label: "Falcon 9 vs Starship vs Electron β",
      prompt: "Compare Crow-AMSAA reliability growth across Falcon 9, Starship, and Electron.",
    },
    {
      tag: "Test Sizing",
      label: "Why 99% / 90% requires 230 tests",
      prompt: "Why does 99% reliability at 90% confidence require 230 zero-failure tests?",
    },
    {
      tag: "Qualification",
      label: "NASA-STD-5012 & SMC-S-016 hot-fire",
      prompt: "How do NASA-STD-5012 and SMC-S-016 connect to propulsion hot-fire qualification?",
    },
  ],
  materials: [
    {
      tag: "Turbopumps",
      label: "Inconel 718 → DFMEA & NASA-STD-5012",
      prompt: "How does Inconel 718 connect to turbopump fault-tree events, DFMEA risk, and NASA-STD-5012?",
    },
    {
      tag: "Cryo Tanks",
      label: "304L stainless vs Al-Li 2195",
      prompt: "Compare 304L stainless steel for Starship tanks vs Al-Li 2195 for Falcon 9 tanks under NASA-STD-5001B.",
    },
    {
      tag: "COPV · Mishaps",
      label: "Carbon-Epoxy COPV & CRS-7 / AMOS-6",
      prompt: "How does Carbon-Epoxy COPV link to CRS-7, AMOS-6, and NASA-STD-5019A?",
    },
  ],
  graph: [
    {
      tag: "Shortest Path",
      label: "COPV → CRS-7 → NASA-STD-5019A",
      prompt: "Trace the shortest cross-domain link from COPV to Falcon 9 CRS-7 and NASA-STD-5019A.",
    },
    {
      tag: "Materials · DFMEA",
      label: "Inconel 718 & Starship Flight 7/8",
      prompt: "Connect Inconel 718 to Starship Flight 7/8, propulsion DFMEA risk, and qualification standards.",
    },
    {
      tag: "Top Bridges",
      label: "Why Falcon 9 & Cape Canaveral lead",
      prompt: "What makes Falcon 9 and Cape Canaveral the top cross-domain bridges in the network?",
    },
  ],
};

const PAGE_LABELS: Record<LabPageId, string> = {
  lab: "Flight Records",
  fleet: "Fleet Health",
  failures: "Failure Atlas",
  systems: "Fault Tree",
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
    const el = composer.current;
    if (!el) return;
    el.style.height = "auto";
    el.style.height = `${Math.min(el.scrollHeight, 120)}px`;
  }, [draft, open]);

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
      if (target instanceof Element && target.closest("[data-ask-toggle], .ls-infotip-panel")) return;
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
      <div className="mt-2.5 flex flex-wrap items-center gap-1.5 border-t border-[rgba(245,245,245,0.08)] pt-2">
        <span className="inline-flex items-center gap-1 font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">
          <Network size={11} aria-hidden="true" />
          Sources
        </span>
        {grounded.dimensions.map((dim) => (
          <span
            key={dim}
            className="rounded-full border border-[rgba(92,184,228,0.26)] bg-[rgba(92,184,228,0.09)] px-2 py-0.5 font-mono text-[10px] text-[#bfe3f7]"
          >
            {dim}
          </span>
        ))}
        {grounded.shortestPaths > 0 ? (
          <span className="font-mono text-[10px] text-[#34d399]">
            {grounded.shortestPaths} {grounded.shortestPaths === 1 ? "path" : "paths"}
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
  const canSend = draft.trim().length > 0 && !sending;

  if (!open) return null;

  return (
    <aside
      ref={panel}
      className="fixed bottom-0 right-0 top-[var(--bar-h,48px)] z-[70] flex w-[min(430px,100vw)] flex-col border-l border-[rgba(245,245,245,0.12)] bg-[rgba(10,13,19,0.95)] shadow-[-24px_0_64px_rgba(0,0,0,0.68)] backdrop-blur-[20px]"
      aria-label="Icarus Lab assistant"
      role="dialog"
    >
      <header className="flex h-[52px] shrink-0 items-center justify-between gap-2 border-b border-[rgba(245,245,245,0.09)] px-4">
        <div className="flex min-w-0 items-center gap-2">
          <span
            className="inline-flex h-6 w-6 shrink-0 items-center justify-center rounded-md border border-[rgba(92,184,228,0.28)] bg-[rgba(92,184,228,0.1)] text-[#7dd3fc]"
            aria-hidden="true"
          >
            <Network size={13} />
          </span>
          <h2 className="m-0 text-[14px] font-semibold tracking-[-0.01em] text-[#f5f5f5]">Ask Icarus</h2>
          <span className="rounded-full border border-[rgba(245,245,245,0.1)] bg-[rgba(245,245,245,0.04)] px-2 py-0.5 font-mono text-[10px] text-[#94a3b8]">
            {PAGE_LABELS[page]}
          </span>
          <InfoTip label="About Ask Icarus" title="Connected Lab sources" align="start">
            <p className="m-0 text-[12px] leading-relaxed text-[#cbd5e1]">
              Searches the 5,548-entity Launch Reliability Graph, 32-row DFMEA &amp; fault tree, 24 rocket materials
              with LOX/H₂ compatibility, Block 5 survival &amp; turnaround cadence, DemRel growth curves, and 97
              verified mishap dossiers.
            </p>
          </InfoTip>
        </div>
        <div className="flex items-center gap-1">
          {messages.length > 0 ? (
            <button
              type="button"
              className="inline-flex h-7 w-7 items-center justify-center rounded-md border border-transparent bg-transparent text-[#94a3b8] transition-colors hover:border-[rgba(245,245,245,0.14)] hover:bg-[rgba(245,245,245,0.05)] hover:text-[#f5f5f5]"
              aria-label="Clear chat"
              title="Clear chat"
              onClick={resetChat}
            >
              <Trash2 size={13} />
            </button>
          ) : null}
          <button
            type="button"
            className="inline-flex h-7 w-7 items-center justify-center rounded-md border border-transparent bg-transparent text-[#94a3b8] transition-colors hover:border-[rgba(245,245,245,0.14)] hover:bg-[rgba(245,245,245,0.05)] hover:text-[#f5f5f5]"
            aria-label="Close Ask drawer"
            title="Close (Esc)"
            onClick={onClose}
          >
            <X size={15} />
          </button>
        </div>
      </header>

      <div
        ref={thread}
        className="flex min-h-0 flex-1 flex-col gap-3 overflow-y-auto overscroll-contain px-4 py-4"
      >
        {messages.length === 0 ? (
          <div className="my-auto flex flex-col items-center gap-6 px-1 py-4">
            <div className="flex flex-col items-center gap-2.5 text-center">
              <div
                className="relative flex h-11 w-11 items-center justify-center rounded-2xl border border-[rgba(92,184,228,0.28)] bg-[radial-gradient(circle_at_30%_25%,rgba(92,184,228,0.22),rgba(16,20,27,0.92))] text-[#7dd3fc] shadow-[0_0_28px_rgba(92,184,228,0.18)]"
                aria-hidden="true"
              >
                <Network size={20} strokeWidth={1.75} />
              </div>
              <p className="m-0 text-[15px] font-medium tracking-[-0.01em] text-[#f1f5f9]">
                Ask across Lab
              </p>
            </div>

            <div className="flex w-full flex-col gap-2">
              {starters.map((item) => (
                <button
                  key={item.prompt}
                  type="button"
                  className="group flex w-full items-center justify-between gap-3 rounded-xl border border-[rgba(245,245,245,0.09)] bg-[rgba(22,27,36,0.65)] px-3.5 py-2.5 text-left transition-all hover:border-[rgba(92,184,228,0.42)] hover:bg-[rgba(92,184,228,0.08)]"
                  onClick={() => void runTurn(item.prompt)}
                >
                  <div className="min-w-0 flex-1">
                    <span className="block font-mono text-[10px] uppercase tracking-[0.06em] text-[#7dd3fc]/80">
                      {item.tag}
                    </span>
                    <span className="mt-0.5 block truncate text-[13px] font-medium text-[#e2e8f0] group-hover:text-white">
                      {item.label}
                    </span>
                  </div>
                  <ArrowUpRight
                    size={15}
                    className="shrink-0 text-[#64748b] transition-transform duration-150 group-hover:-translate-y-0.5 group-hover:translate-x-0.5 group-hover:text-[#7dd3fc]"
                    aria-hidden="true"
                  />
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

      <form className="shrink-0 border-t border-[rgba(245,245,245,0.08)] p-3" onSubmit={onSubmit}>
        <div className="flex items-end gap-2 rounded-xl border border-[rgba(245,245,245,0.13)] bg-[#10141b] px-3 py-2 transition-all focus-within:border-[rgba(92,184,228,0.52)] focus-within:ring-2 focus-within:ring-[rgba(92,184,228,0.16)]">
          <textarea
            ref={composer}
            rows={1}
            value={draft}
            onChange={(event) => setDraft(event.target.value)}
            onKeyDown={onComposerKey}
            aria-label="Ask a reliability question"
            disabled={sending}
            placeholder="Ask about flights, failures, materials…"
            className="max-h-[120px] min-h-[24px] flex-1 resize-none border-0 bg-transparent p-0 text-[13.5px] leading-[1.45] text-[#f5f5f5] placeholder-[#64748b] outline-none focus:outline-none max-sm:text-[16px]"
          />
          {sending ? (
            <button
              type="button"
              className="inline-flex h-7 w-7 shrink-0 items-center justify-center rounded-lg bg-[rgba(248,113,113,0.16)] text-[#fca5a5] transition-colors hover:bg-[rgba(248,113,113,0.26)]"
              aria-label="Stop"
              onClick={stopStream}
            >
              <Square size={12} strokeWidth={2} fill="currentColor" />
            </button>
          ) : (
            <button
              type="submit"
              disabled={!canSend}
              aria-label="Send"
              className={`inline-flex h-7 w-7 shrink-0 items-center justify-center rounded-lg transition-all ${
                canSend
                  ? "bg-[#5cb8e4] text-[#080a0e] hover:bg-[#7dd3fc]"
                  : "bg-[rgba(245,245,245,0.06)] text-[#475569] cursor-not-allowed"
              }`}
            >
              <Send size={13} strokeWidth={2} />
            </button>
          )}
        </div>
      </form>
    </aside>
  );
}
