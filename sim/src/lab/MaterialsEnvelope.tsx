import { useEffect, useMemo, useRef, useState } from "react";
import * as d3 from "d3";
import {
  categoryLabel,
  cryoStrengthGain,
  shortName,
  type MaterialRecord,
  type MaterialReliabilityProps,
} from "./materialsTypes";
import { humanizeToken } from "./ui";

const ZONES = [
  { id: "lh2", label: "LH2", x: 20, color: "rgba(92, 184, 228, 0.16)" },
  { id: "lox", label: "LOX", x: 90, color: "rgba(56, 189, 248, 0.12)" },
  { id: "lch4", label: "CH4", x: 112, color: "rgba(45, 212, 191, 0.12)" },
  { id: "room", label: "Room", x: 295, color: "rgba(226, 164, 58, 0.12)" },
  { id: "hot", label: "Hot", x: 800, color: "rgba(248, 113, 113, 0.12)" },
];

const CATEGORY_COLOR: Record<string, string> = {
  cryogenic_tanks: "#5cb8e4",
  hot_section_propulsion: "#f87171",
  pressure_vessels_structures: "#e2a43a",
  thermal_protection_seals: "#34d399",
};

function tempSpan(material: MaterialRecord): { min: number; max: number; singlePoint: boolean } | null {
  const temps = material.temperature_curve.map((point) => point.temp_k).filter((value) => Number.isFinite(value));
  if (temps.length === 0) return null;
  const min = Math.min(...temps);
  const max = Math.max(...temps);
  return { min, max, singlePoint: Math.abs(max - min) < 0.5 };
}

export function MaterialsEnvelope({
  materials,
  selectedId,
  reliabilityById,
  onSelect,
}: {
  materials: MaterialRecord[];
  selectedId: string | null;
  reliabilityById?: Record<string, MaterialReliabilityProps>;
  onSelect: (id: string) => void;
}) {
  const hostRef = useRef<HTMLDivElement>(null);
  const svgRef = useRef<SVGSVGElement>(null);
  const [size, setSize] = useState({ width: 720, height: 280 });
  const [hover, setHover] = useState<{
    material: MaterialRecord;
    span: { min: number; max: number; singlePoint: boolean };
    x: number;
    y: number;
  } | null>(null);
  const hoverId = hover?.material.id ?? null;

  const rows = useMemo(
    () =>
      materials
        .map((material) => {
          const span = tempSpan(material);
          return span ? { material, span } : null;
        })
        .filter(
          (row): row is { material: MaterialRecord; span: { min: number; max: number; singlePoint: boolean } } =>
            row !== null,
        ),
    [materials],
  );

  useEffect(() => {
    const host = hostRef.current;
    if (!host) return;
    const observer = new ResizeObserver(() => {
      const box = host.getBoundingClientRect();
      if (box.width > 0) setSize({ width: Math.round(box.width), height: Math.max(220, rows.length * 22 + 56) });
    });
    observer.observe(host);
    return () => observer.disconnect();
  }, [rows.length]);

  useEffect(() => {
    const svgEl = svgRef.current;
    if (!svgEl) return;
    const svg = d3.select(svgEl);
    svg.selectAll("*").remove();

    const width = size.width;
    const height = size.height;
    const compact = width < 520;
    const margin = { top: 28, right: 12, bottom: 28, left: compact ? 118 : 132 };
    const innerW = Math.max(40, width - margin.left - margin.right);
    const innerH = Math.max(40, height - margin.top - margin.bottom);
    const x = d3.scaleLinear().domain([4, 1200]).range([0, innerW]);
    const y = d3.scaleBand().domain(rows.map((row) => row.material.id)).range([0, innerH]).padding(0.28);

    svg.attr("viewBox", `0 0 ${width} ${height}`);
    const g = svg.append("g").attr("transform", `translate(${margin.left},${margin.top})`);

    const bands = [
      { x0: 4, x1: 40, fill: "rgba(92, 184, 228, 0.10)" },
      { x0: 40, x1: 130, fill: "rgba(56, 189, 248, 0.08)" },
      { x0: 130, x1: 280, fill: "rgba(148, 163, 184, 0.06)" },
      { x0: 280, x1: 800, fill: "rgba(226, 164, 58, 0.08)" },
      { x0: 800, x1: 1200, fill: "rgba(248, 113, 113, 0.10)" },
    ];
    g.selectAll("rect.zone")
      .data(bands)
      .join("rect")
      .attr("class", "zone")
      .attr("x", (band) => x(band.x0))
      .attr("y", 0)
      .attr("width", (band) => Math.max(0, x(band.x1) - x(band.x0)))
      .attr("height", innerH)
      .attr("fill", (band) => band.fill);

    ZONES.forEach((zone, index) => {
      g.append("line")
        .attr("x1", x(zone.x))
        .attr("x2", x(zone.x))
        .attr("y1", 0)
        .attr("y2", innerH)
        .attr("stroke", "rgba(245,245,245,0.16)")
        .attr("stroke-dasharray", "3 3");
      if (!(compact && zone.id === "lox")) {
        g.append("text")
          .attr("x", x(zone.x))
          .attr("y", index % 2 === 0 ? -16 : -6)
          .attr("text-anchor", "middle")
          .attr("fill", "#94a3b8")
          .attr("font-family", "Fragment Mono, monospace")
          .attr("font-size", 9)
          .text(zone.label);
      }
    });

    const row = g
      .selectAll<SVGGElement, (typeof rows)[0]>("g.mat-env-row")
      .data(rows, (item) => item.material.id)
      .join("g")
      .attr("class", "mat-env-row")
      .style("cursor", "pointer");

    // Invisible full-row hit target so hovering/clicking anywhere on a row is responsive.
    row
      .append("rect")
      .attr("x", -margin.left)
      .attr("y", (item) => (y(item.material.id) ?? 0) - 2)
      .attr("width", width)
      .attr("height", y.bandwidth() + 4)
      .attr("fill", "transparent");

    row
      .append("text")
      .attr("x", -10)
      .attr("y", (item) => (y(item.material.id) ?? 0) + y.bandwidth() / 2)
      .attr("dy", "0.35em")
      .attr("text-anchor", "end")
      .attr("fill", (item) => (item.material.id === selectedId || item.material.id === hoverId ? "#f5f5f5" : "#94a3b8"))
      .attr("font-family", "Barlow, sans-serif")
      .attr("font-size", 11)
      .text((item) => {
        const name = shortName(item.material);
        return compact && name.length > 16 ? `${name.slice(0, 15)}…` : name;
      });

    // Multi-point temperature span bars
    row
      .filter((item) => !item.span.singlePoint)
      .append("rect")
      .attr("x", (item) => x(item.span.min))
      .attr("y", (item) => y(item.material.id) ?? 0)
      .attr("width", (item) => Math.max(6, x(item.span.max) - x(item.span.min)))
      .attr("height", y.bandwidth())
      .attr("rx", 4)
      .attr("fill", (item) => CATEGORY_COLOR[item.material.category] ?? "#5cb8e4")
      .attr("fill-opacity", (item) => {
        if (hoverId && item.material.id !== hoverId && item.material.id !== selectedId) return 0.28;
        return item.material.id === selectedId ? 0.95 : 0.72;
      })
      .attr("stroke", (item) => (item.material.id === selectedId ? "#f5f5f5" : "transparent"))
      .attr("stroke-width", 1.2);

    // Single-temperature point materials rendered as crisp diamond markers (r ≈ 5px)
    const diamondPath = d3.symbol().type(d3.symbolDiamond).size(62)();
    row
      .filter((item) => item.span.singlePoint)
      .append("path")
      .attr("d", diamondPath)
      .attr(
        "transform",
        (item) => `translate(${x(item.span.min)},${(y(item.material.id) ?? 0) + y.bandwidth() / 2})`,
      )
      .attr("fill", (item) => CATEGORY_COLOR[item.material.category] ?? "#5cb8e4")
      .attr("fill-opacity", (item) => {
        if (hoverId && item.material.id !== hoverId && item.material.id !== selectedId) return 0.3;
        return item.material.id === selectedId ? 1 : 0.85;
      })
      .attr("stroke", (item) => (item.material.id === selectedId ? "#f5f5f5" : "#080a0e"))
      .attr("stroke-width", 1.3);

    row
      .on("mousemove", (event: MouseEvent, item) => {
        const host = hostRef.current;
        if (!host) return;
        const bounds = host.getBoundingClientRect();
        setHover({
          material: item.material,
          span: item.span,
          x: event.clientX - bounds.left,
          y: event.clientY - bounds.top,
        });
      })
      .on("mouseleave", () => setHover(null))
      .on("click", (_event, item) => onSelect(item.material.id));

    g.append("g")
      .attr("transform", `translate(0,${innerH})`)
      .call(
        d3
          .axisBottom(x)
          .tickValues([20, 112, 295, 800, 1200])
          .tickFormat((value) => `${value} K`),
      )
      .call((axis) => axis.selectAll("text").attr("fill", "#94a3b8").attr("font-family", "Fragment Mono, monospace").attr("font-size", 10))
      .call((axis) => axis.selectAll("line,path").attr("stroke", "rgba(245,245,245,0.18)"));
  }, [rows, size, selectedId, hoverId, onSelect]);

  const hoverGain = hover ? cryoStrengthGain(hover.material) : null;
  const hoverRel = hover && reliabilityById ? reliabilityById[hover.material.id] : undefined;
  const tooltipWidth = 264;
  const tooltipLeft = hover
    ? hover.x + 14 + tooltipWidth > size.width
      ? Math.max(8, hover.x - tooltipWidth - 14)
      : hover.x + 14
    : 0;
  const tooltipTop = hover ? Math.min(Math.max(8, hover.y - 12), Math.max(8, size.height - 135)) : 0;

  return (
    <div ref={hostRef} className="relative w-full overflow-hidden rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#080a0e]">
      <svg
        ref={svgRef}
        className="block w-full"
        style={{ height: size.height }}
        role="img"
        aria-label="Cryogenic to hot materials operating envelope"
      />
      <div className="flex flex-wrap items-center justify-between gap-2 border-t border-[rgba(245,245,245,0.08)] bg-[rgba(16,20,27,0.5)] px-3 py-1.5 font-mono text-[10.5px] text-[#94a3b8]">
        <div className="flex flex-wrap items-center gap-3">
          <span className="inline-flex items-center gap-1.5">
            <span className="inline-block h-2 w-4 rounded-[2px] bg-[#5cb8e4]" /> Tabulated T span
          </span>
          <span className="inline-flex items-center gap-1.5">
            <span className="inline-block h-2.5 w-2.5 rotate-45 bg-[#e2a43a]" /> Single-point data
          </span>
        </div>
        <span>Hover for room/cryo stats · click to inspect below</span>
      </div>
      {hover ? (
        <div
          className="pointer-events-none absolute z-20 w-[264px] rounded-md border border-[rgba(245,245,245,0.22)] bg-[rgba(16,20,27,0.96)] px-2.5 py-2 font-mono text-[11px] tabular-nums text-[#e2e8f0] shadow-[0_12px_28px_rgba(0,0,0,0.55)]"
          style={{ left: tooltipLeft, top: tooltipTop }}
        >
          <div className="font-sans text-[12px] font-semibold text-[#f5f5f5]">{shortName(hover.material)}</div>
          <div className="text-[#94a3b8]">{categoryLabel(hover.material.category)}</div>
          <div className="mt-1">
            {hover.span.singlePoint
              ? `Single point: ${Math.round(hover.span.min)} K`
              : `Span: ${Math.round(hover.span.min)}–${Math.round(hover.span.max)} K (${hover.material.temperature_curve.length} pts)`}
          </div>
          {hoverGain?.yield ? (
            <div>
              Yield: {hoverGain.yield.roomMpa.toFixed(0)} → {hoverGain.yield.cryoMpa.toFixed(0)} MPa (
              {hoverGain.yield.ratio.toFixed(2)}×)
            </div>
          ) : null}
          {hoverGain?.uts ? (
            <div>
              UTS: {hoverGain.uts.roomMpa.toFixed(0)} → {hoverGain.uts.cryoMpa.toFixed(0)} MPa (
              {hoverGain.uts.ratio.toFixed(2)}×)
            </div>
          ) : null}
          {hoverRel?.lox_compatibility || hoverRel?.hydrogen_embrittlement ? (
            <div className="mt-0.5 text-[#94a3b8]">
              {hoverRel.lox_compatibility ? `LOX: ${humanizeToken(hoverRel.lox_compatibility.rating)}` : ""}
              {hoverRel.lox_compatibility && hoverRel.hydrogen_embrittlement ? " · " : ""}
              {hoverRel.hydrogen_embrittlement ? `H₂: ${humanizeToken(hoverRel.hydrogen_embrittlement.susceptibility)}` : ""}
            </div>
          ) : null}
        </div>
      ) : null}
    </div>
  );
}
