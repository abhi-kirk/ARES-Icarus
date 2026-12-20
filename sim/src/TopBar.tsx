import { useEffect, useRef, useState } from "react";
import { Feedback } from "./Feedback";
import { COMING_SOON, DOORS } from "./doors";
import { follow } from "./route";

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
        Icarus
      </a>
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
        </nav>
        {note ? (
          <p className="nav-note" role="status" aria-live="polite">
            {note}
          </p>
        ) : null}
      </div>
      <div className="bar-end">
        {dynamics ? (
          <button type="button" className="ask" data-ask-toggle aria-pressed={asking} onClick={onAsk}>
            Ask
          </button>
        ) : null}
        <Feedback />
      </div>
    </header>
  );
}
