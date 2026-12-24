import { useEffect, useMemo, useRef, useState } from "react";
import * as d3 from "d3";
import { shortName, type MaterialRecord } from "./materialsTypes";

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

function tempSpan(material: MaterialRecord): { min: number; max: number } | null {
  const temps = material.temperature_curve.map((point) => point.temp_k).filter((value) => Number.isFinite(value));
  if (temps.length === 0) return null;
  return { min: Math.min(...temps), max: Math.max(...temps) };
}

export function MaterialsEnvelope({
  materials,
  selectedId,
  onSelect,
}: {
  materials: MaterialRecord[];
  selectedId: string | null;
  onSelect: (id: string) => void;
}) {
  const hostRef = useRef<HTMLDivElement>(null);
  const svgRef = useRef<SVGSVGElement>(null);
  const [size, setSize] = useState({ width: 720, height: 280 });
  const [hoverId, setHoverId] = useState<string | null>(null);

  const rows = useMemo(
    () =>
      materials
        .map((material) => {
          const span = tempSpan(material);
          return span ? { material, span } : null;
        })
        .filter((row): row is { material: MaterialRecord; span: { min: number; max: number } } => row !== null),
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

    row
      .append("rect")
      .attr("x", (item) => x(item.span.min))
      .attr("y", (item) => y(item.material.id) ?? 0)
      .attr("width", (item) => Math.max(3, x(item.span.max) - x(item.span.min)))
      .attr("height", y.bandwidth())
      .attr("rx", 4)
      .attr("fill", (item) => CATEGORY_COLOR[item.material.category] ?? "#5cb8e4")
      .attr("fill-opacity", (item) => {
        if (hoverId && item.material.id !== hoverId && item.material.id !== selectedId) return 0.28;
        return item.material.id === selectedId ? 0.95 : 0.72;
      })
      .attr("stroke", (item) => (item.material.id === selectedId ? "#f5f5f5" : "transparent"))
      .attr("stroke-width", 1.2);

    row
      .on("mouseenter", (_event, item) => setHoverId(item.material.id))
      .on("mouseleave", () => setHoverId(null))
      .on("click", (_event, item) => onSelect(item.material.id));

    g.append("g")
      .attr("transform", `translate(0,${innerH})`)
      .call(
        d3
          .axisBottom(x)
          .tickValues([4, 20, 112, 295, 800, 1200])
          .tickFormat((value) => `${value}`),
      )
      .call((axis) => axis.selectAll("text").attr("fill", "#94a3b8").attr("font-family", "Fragment Mono, monospace").attr("font-size", 10))
      .call((axis) => axis.selectAll("line,path").attr("stroke", "rgba(245,245,245,0.18)"));
  }, [rows, size, selectedId, hoverId, onSelect]);

  return (
    <div ref={hostRef} className="relative w-full overflow-hidden rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#080a0e]">
      <svg
        ref={svgRef}
        className="block w-full"
        style={{ height: size.height }}
        role="img"
        aria-label="Cryogenic to hot materials operating envelope"
      />
    </div>
  );
}
