import { useEffect, useRef, useState } from "react";
import { About } from "./About";
import { Feedback } from "./Feedback";
import { COMING_SOON, DOORS } from "./doors";
import { follow } from "./route";

function BrandMark() {
  return (
    <svg
      className="wordmark-mark"
      viewBox="0 0 24 24"
      fill="none"
      stroke="currentColor"
      strokeWidth="1.9"
      strokeLinecap="round"
      strokeLinejoin="round"
      aria-hidden="true"
    >
      {/* Lucide rocket, matching public/favicon.svg. ISC License. */}
      <path d="M12 15v5s3.03-.55 4-2c1.08-1.62 0-5 0-5" />
      <path d="M4.5 16.5c-1.5 1.26-2 5-2 5s3.74-.5 5-2c.71-.84.7-2.13-.09-2.91a2.18 2.18 0 0 0-2.91-.09" />
      <path d="M9 12a22 22 0 0 1 2-3.95A12.88 12.88 0 0 1 22 2c0 2.72-.78 7.5-6 11a22.4 22.4 0 0 1-4 2z" />
      <path d="M9 12H4s.55-3.03 2-4c1.62-1.08 5 .05 5 .05" />
    </svg>
  );
}

export function TopBar({
  dynamics,
  current,
  asking,
  onAsk,
}: {
  dynamics: boolean;
  current: string;
  asking: boolean;
  onAsk: () => void;
}) {
  const [note, setNote] = useState("");
  const comingSoonRef = useRef<HTMLButtonElement>(null);

  useEffect(() => {
    if (!note) return;

    const clearIfElsewhere = (event: PointerEvent) => {
      const target = event.target;
      if (!(target instanceof Node)) return;
      if (comingSoonRef.current?.contains(target)) return;
      setNote("");
    };

    const clearOnEscape = (event: KeyboardEvent) => {
      if (event.key === "Escape") setNote("");
    };

    window.addEventListener("pointerdown", clearIfElsewhere);
    window.addEventListener("keydown", clearOnEscape);
    return () => {
      window.removeEventListener("pointerdown", clearIfElsewhere);
      window.removeEventListener("keydown", clearOnEscape);
    };
  }, [note]);

  return (
    <header className="topbar">
      <a className="wordmark" href="/" onClick={(event) => follow(event, "/")}>
        <BrandMark />
        <span>
          Icarus<span className="wordmark-sub">-S</span>
        </span>
      </a>
      <span className="nav-divider" aria-hidden="true" />
      <div className="nav-block">
        <nav className="nav" aria-label="Site">
          {DOORS.map((door) =>
            door.href ? (
              <a
                key={door.id}
                className={door.id === current ? "nav-link is-current" : "nav-link"}
                href={door.href}
                onClick={(event) => {
                  setNote("");
                  follow(event, door.href);
                }}
              >
                {door.name}
              </a>
            ) : (
              <button
                key={door.id}
                ref={comingSoonRef}
                className="nav-link"
                type="button"
                title={COMING_SOON}
                onClick={() => setNote(COMING_SOON)}
              >
                {door.name}
              </button>
            ),
          )}
          <a
            className={current === "lab" ? "nav-link is-current" : "nav-link"}
            href="/lab"
            onClick={(event) => {
              setNote("");
              follow(event, "/lab");
            }}
          >
            Lab
          </a>
        </nav>
        {note ? (
          <p className="nav-note" role="status" aria-live="polite">
            {note}
          </p>
        ) : null}
      </div>
      <div className="bar-end">
        <About />
        <Feedback />
        {dynamics ? (
          <button type="button" className="ask" data-ask-toggle aria-pressed={asking} onClick={onAsk}>
            Ask
          </button>
        ) : null}
      </div>
    </header>
  );
}
