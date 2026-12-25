import { useEffect, useRef, type ReactNode, type RefObject } from "react";
import * as Popover from "@radix-ui/react-popover";
import { Info, X } from "lucide-react";

export function useDrawerFocus(open: boolean, drawerRef: RefObject<HTMLElement | null>) {
  const previousFocusRef = useRef<HTMLElement | null>(null);
  const wasOpenRef = useRef(false);

  useEffect(() => {
    if (open) {
      if (!wasOpenRef.current) {
        previousFocusRef.current = document.activeElement instanceof HTMLElement ? document.activeElement : null;
      }
      wasOpenRef.current = true;
      const frame = window.requestAnimationFrame(() => {
        const drawer = drawerRef.current;
        if (!drawer) return;
        const focusTarget =
          drawer.querySelector<HTMLElement>(
            "button:not([disabled]), [href], input:not([disabled]), select:not([disabled]), textarea:not([disabled]), [tabindex]:not([tabindex='-1'])",
          ) ?? drawer;
        focusTarget.focus({ preventScroll: true });
      });
      return () => window.cancelAnimationFrame(frame);
    }
    if (!wasOpenRef.current) return;
    wasOpenRef.current = false;
    const prev = previousFocusRef.current;
    previousFocusRef.current = null;
    if (prev && prev.isConnected) {
      prev.focus({ preventScroll: true });
    }
  }, [open, drawerRef]);

  useEffect(() => {
    return () => {
      if (!wasOpenRef.current) return;
      const prev = previousFocusRef.current;
      previousFocusRef.current = null;
      if (prev && prev.isConnected) {
        prev.focus({ preventScroll: true });
      }
    };
  }, []);
}

export type LabTone = "neutral" | "accent" | "nominal" | "warn" | "critical";

export function InfoTip({
  label,
  title,
  children,
  align = "start",
}: {
  label: string;
  title?: string;
  children: ReactNode;
  align?: "start" | "center" | "end";
}) {
  return (
    <Popover.Root>
      <Popover.Trigger asChild>
        <button type="button" className="ls-infotip-btn" aria-label={label}>
          <Info size={14} strokeWidth={1.8} aria-hidden="true" />
        </button>
      </Popover.Trigger>
      <Popover.Portal>
        <Popover.Content className="ls-infotip-panel" sideOffset={8} align={align} collisionPadding={12}>
          {title ? (
            <div className="ls-infotip-head">
              <strong>{title}</strong>
              <Popover.Close asChild>
                <button type="button" className="ls-infotip-close" aria-label="Close info">
                  <X size={13} strokeWidth={1.8} aria-hidden="true" />
                </button>
              </Popover.Close>
            </div>
          ) : null}
          <div className="ls-infotip-body">{children}</div>
          <Popover.Arrow className="ls-infotip-arrow" width={10} height={5} />
        </Popover.Content>
      </Popover.Portal>
    </Popover.Root>
  );
}

export function KpiTile({
  label,
  value,
  sub,
  tone = "neutral",
  info,
}: {
  label: string;
  value: string;
  sub?: string;
  tone?: LabTone;
  info?: ReactNode;
}) {
  return (
    <div className={`ls-kpi is-${tone}`}>
      <div className="ls-kpi-head">
        <span className="ls-kpi-label">{label}</span>
        {info ? <InfoTip label={`Info: ${label}`} title={label}>{info}</InfoTip> : null}
      </div>
      <strong className="ls-kpi-val">{value}</strong>
      {sub ? <span className="ls-kpi-sub">{sub}</span> : null}
    </div>
  );
}

export function Badge({
  children,
  tone = "neutral",
  dot = false,
}: {
  children: ReactNode;
  tone?: LabTone;
  dot?: boolean;
}) {
  return (
    <span className={`ls-badge is-${tone}`}>
      {dot ? <span className="ls-badge-dot" aria-hidden="true" /> : null}
      {children}
    </span>
  );
}

export function SegmentedControl<T extends string>({
  ariaLabel,
  value,
  options,
  onChange,
  compact = false,
}: {
  ariaLabel: string;
  value: T;
  options: Array<{ value: T; label: string; count?: number }>;
  onChange: (value: T) => void;
  compact?: boolean;
}) {
  return (
    <div className={compact ? "ls-seg is-compact" : "ls-seg"} role="group" aria-label={ariaLabel}>
      {options.map((opt) => {
        const active = opt.value === value;
        return (
          <button
            key={opt.value}
            type="button"
            className={active ? "ls-seg-btn is-current" : "ls-seg-btn"}
            aria-pressed={active}
            onClick={() => onChange(opt.value)}
          >
            <span>{opt.label}</span>
            {opt.count !== undefined ? <span className="ls-seg-count">{opt.count}</span> : null}
          </button>
        );
      })}
    </div>
  );
}

export function LabSlider({
  label,
  valueText,
  value,
  min,
  max,
  step,
  ariaLabel,
  info,
  onChange,
}: {
  label: string;
  valueText: string;
  value: number;
  min: number;
  max: number;
  step: number;
  ariaLabel?: string;
  info?: ReactNode;
  onChange: (value: number) => void;
}) {
  const span = max - min;
  const pct = span > 0 ? Math.max(0, Math.min(100, ((value - min) / span) * 100)) : 0;
  return (
    <label className="ls-slider">
      <div className="ls-slider-head">
        <span className="ls-slider-label">
          {label}
          {info ? <InfoTip label={`Info: ${label}`} title={label}>{info}</InfoTip> : null}
        </span>
        <span className="ls-slider-val">{valueText}</span>
      </div>
      <input
        type="range"
        className="ls-range"
        min={min}
        max={max}
        step={step}
        value={value}
        aria-label={ariaLabel ?? label}
        style={{ ["--ls-fill" as string]: `${pct}%` }}
        onChange={(event) => onChange(Number(event.target.value))}
      />
    </label>
  );
}

const TOKEN_OVERRIDES: Record<string, string> = {
  U: "Unclassified",
  unknown: "Unknown",
  null: "—",
  total_failure: "Total failure",
  partial_failure: "Partial failure",
  launch_failure: "Launch failure",
  pad_failure: "Pad failure",
  recovery_failure: "Recovery failure",
  endoatmospheric: "Endoatmospheric",
  exoatmospheric: "Exoatmospheric",
  orbital: "Orbital",
  suborbital: "Suborbital",
  cryogenic_tanks: "Cryogenic tanks",
  hot_section: "Hot section",
  pressure_vessels: "Pressure vessels",
  tps_seals: "TPS & seals",
  family: "Rocket family",
  vehicle: "Vehicle variant",
  site: "Launch site",
  launch: "Historical launch",
  flight: "Telemetry flight",
  booster: "Booster serial",
  program: "Launch program",
  mishap: "Mishap report",
  organization: "Operator / agency",
  material: "Material",
  subsystem: "Subsystem",
  standard: "Qual standard",
  scene: "Physics model",
  fault_event: "Fault-tree event",
  qual_factor: "Qual test factor",
  gap_fill: "Gap fill",
  failure_event: "Failure event",
  failure_mode: "Failure mode",
  failure_class: "Failure class",
  tvc_gimbal: "TVC & gimbal",
  stage_sep_fairing: "Stage sep & fairing",
  guidance_avionics_sw: "Guidance & avionics",
  structures_tank_copv: "Structures & COPV",
  propulsion_turbopump: "Propulsion · Turbopump",
  propulsion_valves_feed: "Propulsion · Valves & feed",
  propulsion_chamber_nozzle: "Propulsion · Chamber & nozzle",
  staged_combustion_ox: "Ox-rich staged combustion",
  staged_combustion_ff: "Full-flow staged combustion",
  staged_combustion_ffsc: "Full-flow staged combustion",
  gas_generator: "Gas generator",
  electric_pump: "Electric pump",
};

export function humanizeToken(raw: string | null | undefined): string {
  if (raw === null || raw === undefined) return "—";
  const trimmed = String(raw).trim();
  if (!trimmed) return "—";
  if (TOKEN_OVERRIDES[trimmed]) return TOKEN_OVERRIDES[trimmed];
  return trimmed
    .replace(/[_-]+/g, " ")
    .replace(/\s+/g, " ")
    .replace(/^[a-z]/, (ch) => ch.toUpperCase());
}
