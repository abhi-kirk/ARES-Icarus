import { useEffect, useId, useRef, useState } from "react";

const LINKS = [
  { label: "GitHub", href: "https://github.com/abhi-kirk/ARES-Icarus", external: true },
  { label: "LinkedIn", href: "https://www.linkedin.com/in/ncsuajain/", external: true },
  { label: "Email", href: "mailto:abhikirk@icloud.com", external: false },
];

export function About() {
  const panelId = useId();
  const root = useRef<HTMLDivElement>(null);
  const triggerRef = useRef<HTMLButtonElement>(null);
  const [open, setOpen] = useState(false);

  useEffect(() => {
    if (!open) return;
    const onKey = (event: KeyboardEvent) => {
      if (event.key === "Escape") {
        setOpen(false);
        triggerRef.current?.focus();
      }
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

  return (
    <div className="about" ref={root}>
      <button
        ref={triggerRef}
        type="button"
        className="topbar-ghost"
        aria-expanded={open}
        aria-controls={panelId}
        onClick={() => setOpen((value) => !value)}
      >
        About
      </button>
      {open ? (
        <div id={panelId} className="about-panel" role="dialog" aria-label="About Icarus-S">
          <p className="about-title">
            Icarus<span className="wordmark-sub">-S</span>
          </p>
          <p className="about-copy">Icarus is my study of rockets and their reliability</p>
          <dl className="about-list">
            <dt>Icarus{"\u2011"}S</dt>
            <dd>This site: rocket dynamics lessons, flight &amp; reliability simulator</dd>
            <dt>
              Icarus{"\u2011"}
              <span className="roman">I</span>
            </dt>
            <dd>High-power rocketry (NAR) at Snow Ranch, CA, USA</dd>
          </dl>
          <div className="about-meta">
            <p className="about-author">Built by Abhi Jain</p>
            <div className="about-links">
              {LINKS.map((link) => (
                <a
                  key={link.label}
                  href={link.href}
                  target={link.external ? "_blank" : undefined}
                  rel={link.external ? "noreferrer" : undefined}
                >
                  {link.label}
                </a>
              ))}
            </div>
          </div>
        </div>
      ) : null}
    </div>
  );
}
