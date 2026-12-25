import { useEffect, useMemo, useRef, useState } from "react";
import * as d3 from "d3";
import { buildSunburstTree, type SunburstNode, type SunburstRing } from "./failureSunburst";
import type { FailureAtlasEvent } from "./failureTypes";

type SunburstDatum = SunburstNode & {
  current?: ArcState;
  target?: ArcState;
};

type ArcState = {
  x0: number;
  x1: number;
  y0: number;
  y1: number;
};

type ArcNode = d3.HierarchyRectangularNode<SunburstDatum>;

const RING_COLORS = ["#5cb8e4", "#34d399", "#e2a43a", "#a78bfa", "#fb7185", "#38bdf8", "#f59e0b", "#2dd4bf"];

function prefersReducedMotion(): boolean {
  return window.matchMedia("(prefers-reduced-motion: reduce)").matches;
}

function arcVisible(d: ArcState): boolean {
  return d.y1 <= 4 && d.y0 >= 1 && d.x1 > d.x0;
}

function labelVisible(d: ArcState): boolean {
  const span = d.x1 - d.x0;
  if (!(d.y1 <= 4 && d.y0 >= 1 && d.x1 > d.x0)) return false;
  if (d.y0 >= 3) return span > 0.22;
  if (d.y0 >= 2) return span > 0.16;
  return span > 0.18;
}

function labelTransform(d: ArcState, depthScale: number): string {
  const x = (((d.x0 + d.x1) / 2) * 180) / Math.PI;
  const y = ((d.y0 + d.y1) / 2) * depthScale;
  return `rotate(${x - 90}) translate(${y},0) rotate(${x < 180 ? 0 : 180})`;
}

export function FailureSunburst({
  events,
  includeUnknown,
  ring,
  focusKey,
  onFocus,
}: {
  events: FailureAtlasEvent[];
  includeUnknown: boolean;
  ring: SunburstRing;
  focusKey: string;
  onFocus: (node: SunburstNode | null) => void;
}) {
  const hostRef = useRef<HTMLDivElement>(null);
  const plotRef = useRef<HTMLDivElement>(null);
  const svgRef = useRef<SVGSVGElement>(null);
  const onFocusRef = useRef(onFocus);
  const focusKeyRef = useRef(focusKey);
  const zoomByKeyRef = useRef<((key: string) => void) | null>(null);
  onFocusRef.current = onFocus;
  focusKeyRef.current = focusKey;
  const [size, setSize] = useState({ width: 420, height: 400 });
  const [hover, setHover] = useState<{ name: string; count: number; share: number; x: number; y: number } | null>(null);

  const tree = useMemo(() => buildSunburstTree(events, includeUnknown, ring), [events, includeUnknown, ring]);

  useEffect(() => {
    const plot = plotRef.current;
    if (!plot) return;
    const observer = new ResizeObserver(() => {
      const box = plot.getBoundingClientRect();
      if (box.width > 0 && box.height > 0) setSize({ width: Math.round(box.width), height: Math.round(box.height) });
    });
    observer.observe(plot);
    return () => observer.disconnect();
  }, []);

  useEffect(() => {
    const svgEl = svgRef.current;
    if (!svgEl) return;
    const svg = d3.select(svgEl);
    svg.selectAll("*").remove();

    const width = size.width;
    const height = size.height;
    svg.attr("viewBox", `0 0 ${width} ${height}`).attr("preserveAspectRatio", "xMidYMid meet");
    const radius = Math.max(72, Math.min(width, height) / 2 - 12);
    const g = svg.append("g").attr("transform", `translate(${width / 2},${height / 2})`);

    const hierarchy = d3
      .hierarchy<SunburstDatum>(tree)
      .sum((node) => (node.children && node.children.length > 0 ? 0 : node.count))
      .sort((a, b) => (b.value ?? 0) - (a.value ?? 0));

    const depthSpan = Math.max(1, hierarchy.height + 1);
    const depthScale = radius / depthSpan;
    const root = d3.partition<SunburstDatum>().size([2 * Math.PI, depthSpan])(hierarchy) as ArcNode;
    root.each((node) => {
      node.data.current = { x0: node.x0, x1: node.x1, y0: node.y0, y1: node.y1 };
    });

    const palette = new Map<string, string>();
    (root.children ?? []).forEach((child, idx) => {
      palette.set(child.data.key, RING_COLORS[idx % RING_COLORS.length]);
    });

    const arc = d3
      .arc<ArcState>()
      .startAngle((d) => d.x0)
      .endAngle((d) => d.x1)
      .padAngle((d) => Math.min((d.x1 - d.x0) / 2, 0.005))
      .padRadius(depthScale * 1.5)
      .innerRadius((d) => d.y0 * depthScale)
      .outerRadius((d) => Math.max(d.y0 * depthScale, d.y1 * depthScale - 1));

    const descendants = root.descendants().slice(1) as ArcNode[];

    const path = g
      .append("g")
      .selectAll<SVGPathElement, ArcNode>("path")
      .data(descendants)
      .join("path")
      .attr("fill", (node) => {
        const ancestor = node.ancestors().find((item) => item.depth === 1) ?? node;
        const base = palette.get(ancestor.data.key) ?? "#5cb8e4";
        const hsl = d3.hsl(base);
        hsl.l = Math.max(0.52, Math.min(0.68, 0.62 - (node.depth - 1) * 0.05));
        return hsl.formatHex();
      })
      .attr("fill-opacity", (node) => (arcVisible(node.data.current!) ? 0.92 : 0))
      .attr("pointer-events", (node) => (arcVisible(node.data.current!) ? "auto" : "none"))
      .attr("stroke", "#080a0e")
      .attr("stroke-width", 1)
      .attr("d", (node) => arc(node.data.current!) ?? "")
      .style("cursor", "pointer");

    const label = g
      .append("g")
      .attr("pointer-events", "none")
      .attr("text-anchor", "middle")
      .selectAll<SVGTextElement, ArcNode>("text")
      .data(descendants)
      .join("text")
      .attr("fill", "#080a0e")
      .attr("font-family", "Barlow, sans-serif")
      .attr("font-size", 10.5)
      .attr("font-weight", 600)
      .attr("dy", "0.35em")
      .attr("fill-opacity", (node) => (labelVisible(node.data.current!) ? 1 : 0))
      .attr("transform", (node) => labelTransform(node.data.current!, depthScale))
      .text((node) => (node.data.name.length > 16 ? `${node.data.name.slice(0, 15)}…` : node.data.name));

    const center = g.append("g").style("cursor", "pointer");
    center
      .append("circle")
      .attr("r", Math.max(36, depthScale * 0.92))
      .attr("fill", "#10141b")
      .attr("stroke", "rgba(245,245,245,0.16)");
    const centerCount = center
      .append("text")
      .attr("text-anchor", "middle")
      .attr("y", -6)
      .attr("fill", "#f5f5f5")
      .attr("font-family", "Fragment Mono, monospace")
      .attr("font-size", 18)
      .attr("font-weight", 600);
    const centerLabel = center
      .append("text")
      .attr("text-anchor", "middle")
      .attr("y", 14)
      .attr("fill", "#94a3b8")
      .attr("font-family", "Barlow, sans-serif")
      .attr("font-size", 11);

    let focus: ArcNode = root;

    function paintCenter(node: ArcNode) {
      centerCount.text(String(node.value ?? node.data.count));
      centerLabel.text(node.depth === 0 ? (includeUnknown ? "All events" : "Classified") : node.data.name);
    }

    function zoomTo(node: ArcNode, notify: boolean) {
      focus = node;
      paintCenter(node);
      if (notify) onFocusRef.current(node.depth === 0 ? null : node.data);

      root.each((item) => {
        item.data.target = {
          x0: Math.max(0, Math.min(1, (item.x0 - node.x0) / Math.max(0.0001, node.x1 - node.x0))) * 2 * Math.PI,
          x1: Math.max(0, Math.min(1, (item.x1 - node.x0) / Math.max(0.0001, node.x1 - node.x0))) * 2 * Math.PI,
          y0: Math.max(0, item.y0 - node.depth),
          y1: Math.max(0, item.y1 - node.depth),
        };
      });

      const duration = prefersReducedMotion() ? 0 : 650;
      path
        .transition()
        .duration(duration)
        .tween("data", function tweenData(d) {
          const i = d3.interpolate(d.data.current!, d.data.target!);
          return (time: number) => {
            d.data.current = i(time);
          };
        })
        .attr("fill-opacity", (d) => (arcVisible(d.data.target!) ? 0.92 : 0))
        .attr("pointer-events", (d) => (arcVisible(d.data.target!) ? "auto" : "none"))
        .attrTween("d", (d) => () => arc(d.data.current!) ?? "");

      label
        .transition()
        .duration(duration)
        .attr("fill-opacity", (d) => (labelVisible(d.data.target!) ? 1 : 0))
        .attrTween("transform", (d) => () => labelTransform(d.data.current!, depthScale));
    }

    paintCenter(root);

    path.on("click", (event, node) => {
      event.stopPropagation();
      setHover(null);
      zoomTo(node, true);
    });
    path
      .on("mouseenter", function onEnter(event, node) {
        const box = plotRef.current?.getBoundingClientRect();
        if (!box) return;
        const total = root.value || 1;
        setHover({
          name: node.data.name,
          count: node.value ?? node.data.count,
          share: (node.value ?? node.data.count) / total,
          x: event.clientX - box.left + 12,
          y: event.clientY - box.top + 12,
        });
        d3.select(this).attr("fill-opacity", 1);
      })
      .on("mousemove", (event) => {
        const box = plotRef.current?.getBoundingClientRect();
        if (!box) return;
        setHover((current) =>
          current ? { ...current, x: event.clientX - box.left + 12, y: event.clientY - box.top + 12 } : current,
        );
      })
      .on("mouseleave", function onLeave(_event, node) {
        setHover(null);
        d3.select(this).attr("fill-opacity", arcVisible(node.data.current!) ? 0.92 : 0);
      });

    center.on("click", () => {
      setHover(null);
      if (focus.parent) zoomTo(focus.parent, true);
      else onFocusRef.current(null);
    });

    zoomByKeyRef.current = (key: string) => {
      if (!key || key === "root") {
        if (focus !== root) zoomTo(root, false);
        return;
      }
      const match = descendants.find((node) => node.data.key === key);
      if (match && focus !== match) zoomTo(match, false);
    };

    const wanted = focusKeyRef.current;
    if (wanted && wanted !== "root") {
      const match = descendants.find((node) => node.data.key === wanted);
      if (match) zoomTo(match, false);
    }

    return () => {
      zoomByKeyRef.current = null;
      svg.selectAll("*").remove();
    };
  }, [tree, size, includeUnknown]);

  useEffect(() => {
    zoomByKeyRef.current?.(focusKey);
  }, [focusKey]);

  return (
    <div ref={hostRef} className="relative flex h-full min-h-[360px] w-full flex-col overflow-hidden">
      <div ref={plotRef} className="relative min-h-[300px] w-full flex-1 overflow-hidden">
        <svg
          ref={svgRef}
          className="absolute inset-0 block h-full w-full"
          role="img"
          aria-label="Zoomable failure sunburst"
        />
        {hover ? (
          <div
            className="pointer-events-none absolute z-20 rounded-md border border-[rgba(245,245,245,0.22)] bg-[rgba(16,20,27,0.92)] px-2.5 py-1.5 shadow-[0_12px_28px_rgba(0,0,0,0.45)] backdrop-blur-[14px]"
            style={{ left: Math.min(hover.x, Math.max(8, size.width - 190)), top: Math.max(8, hover.y) }}
            role="status"
          >
            <strong className="block text-[12px] font-semibold text-[#f5f5f5]">{hover.name}</strong>
            <span className="font-mono text-[11px] tabular-nums text-[#94a3b8]">
              {hover.count.toLocaleString("en-US")} · {(hover.share * 100).toFixed(1)}%
            </span>
          </div>
        ) : null}
      </div>
    </div>
  );
}
