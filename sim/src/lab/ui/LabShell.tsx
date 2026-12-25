import { useEffect, useRef, type ReactNode } from "react";
import { Activity, AlertTriangle, GitBranch, HeartPulse, Layers, Network, ShieldCheck } from "lucide-react";
import { follow } from "../../route";
import { InfoTip } from "./LabPrimitives";

export type LabRouteId = "lab" | "fleet" | "failures" | "systems" | "demrel" | "materials" | "graph";

type LabNavItem = {
  id: LabRouteId;
  href: string;
  label: string;
  shortLabel: string;
  icon: typeof Activity;
};

export const LAB_NAV_ITEMS: LabNavItem[] = [
  { id: "lab", href: "/lab", label: "Flight Records", shortLabel: "Flights", icon: Activity },
  { id: "fleet", href: "/lab/fleet", label: "Fleet Health", shortLabel: "Fleet", icon: HeartPulse },
  { id: "failures", href: "/lab/failures", label: "Failure Atlas", shortLabel: "Failures", icon: AlertTriangle },
  { id: "systems", href: "/lab/systems", label: "Fault Tree", shortLabel: "Fault Tree", icon: GitBranch },
  { id: "demrel", href: "/lab/demrel", label: "DemRel", shortLabel: "DemRel", icon: ShieldCheck },
  { id: "materials", href: "/lab/materials", label: "Materials", shortLabel: "Materials", icon: Layers },
  { id: "graph", href: "/lab/graph", label: "Reliability Graph", shortLabel: "Graph", icon: Network },
];

export function LabShell({
  active,
  title,
  subtitle,
  infoTitle,
  infoBody,
  actions,
  kpis,
  fullBleed = false,
  children,
}: {
  active: LabRouteId;
  title: string;
  subtitle?: string;
  infoTitle?: string;
  infoBody?: ReactNode;
  actions?: ReactNode;
  kpis?: ReactNode;
  fullBleed?: boolean;
  children: ReactNode;
}) {
  const activeLinkRef = useRef<HTMLAnchorElement>(null);

  useEffect(() => {
    const el = activeLinkRef.current;
    if (!el || typeof el.scrollIntoView !== "function") return;
    el.scrollIntoView({ block: "nearest", inline: "center", behavior: "auto" });
  }, [active]);

  return (
    <div className={fullBleed ? "ls-shell is-fullbleed" : "ls-shell"}>
      <nav className="ls-subnav" aria-label="Lab modules">
        <div className="ls-subnav-inner">
          {LAB_NAV_ITEMS.map((item) => {
            const Icon = item.icon;
            const current = item.id === active;
            return (
              <a
                key={item.id}
                ref={current ? activeLinkRef : undefined}
                href={item.href}
                className={current ? "ls-subnav-link is-current" : "ls-subnav-link"}
                aria-current={current ? "page" : undefined}
                onClick={(event) => follow(event, item.href)}
              >
                <Icon className="ls-subnav-icon" size={14} strokeWidth={1.75} aria-hidden="true" />
                <span>{item.label}</span>
              </a>
            );
          })}
        </div>
      </nav>

      <main className="ls-main" id="reading-main" tabIndex={-1}>
        <header className="ls-head">
          <div className="ls-head-copy">
            <div className="ls-title-row">
              <h1>{title}</h1>
              {infoBody ? <InfoTip label={`About ${title}`} title={infoTitle ?? title}>{infoBody}</InfoTip> : null}
            </div>
            {subtitle ? <p className="ls-subtitle">{subtitle}</p> : null}
          </div>
          {actions ? <div className="ls-head-actions">{actions}</div> : null}
        </header>

        {kpis ? (
          <section className="ls-kpis" aria-label={`${title} metrics`}>
            {kpis}
          </section>
        ) : null}

        {children}
      </main>
    </div>
  );
}
