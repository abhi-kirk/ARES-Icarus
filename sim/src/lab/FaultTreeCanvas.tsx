import { useEffect, useMemo, useRef, useState } from "react";
import * as d3 from "d3";
import { Maximize2, Minus, Plus } from "lucide-react";
import { formatProbability, type FaultNode, type FaultTreeAnalysis, type InjectionMode } from "./faultTree";
import {
  affectedIds,
  gateBadge,
  toFaultTreeDatum,
  type FaultTreeDatum,
  type TreeOrientation,
} from "./faultTreeLayout";

type LaidOut = d3.HierarchyPointNode<FaultTreeDatum>;

const NODE_W = 184;
const NODE_H = 38;
const GATE_W = 224;
const GATE_H = 44;
const MIN_FIT_SCALE = 0.68;

function prefersReducedMotion(): boolean {
  return window.matchMedia("(prefers-reduced-motion: reduce)").matches;
}

function linkPath(orientation: TreeOrientation, source: LaidOut, target: LaidOut): string {
  if (orientation === "ltr") {
    const sx = source.y + GATE_W / 2;
    const sy = source.x;
    const tx = target.y - (target.data.kind === "gate" ? GATE_W : NODE_W) / 2;
    const ty = target.x;
    const mx = (sx + tx) / 2;
    return `M${sx},${sy}C${mx},${sy} ${mx},${ty} ${tx},${ty}`;
  }
  const sx = source.x;
  const sy = source.y + GATE_H / 2;
  const tx = target.x;
  const ty = target.y - (target.data.kind === "gate" ? GATE_H : NODE_H) / 2;
  const my = (sy + ty) / 2;
  return `M${sx},${sy}C${sx},${my} ${tx},${my} ${tx},${ty}`;
}

function nodeTone(datum: FaultTreeDatum, failed: Set<string>, degraded: Set<string>): "critical" | "warn" | "idle" {
  if (datum.failed || failed.has(datum.id)) return "critical";
  if (datum.degraded || degraded.has(datum.id)) return "warn";
  return "idle";
}

export function FaultTreeCanvas({
  tree,
  analysis,
  injections,
  collapsed,
  selectedId,
  orientation,
  onSelect,
  onToggle,
  onForce,
}: {
  tree: FaultNode;
  analysis: FaultTreeAnalysis;
  injections: Record<string, InjectionMode>;
  collapsed: Record<string, boolean>;
  selectedId: string;
  orientation: TreeOrientation;
  onSelect: (id: string) => void;
  onToggle: (id: string) => void;
  onForce: (id: string) => void;
}) {
  const hostRef = useRef<HTMLDivElement>(null);
  const svgRef = useRef<SVGSVGElement>(null);
  const zoomRef = useRef<d3.ZoomBehavior<SVGSVGElement, unknown> | null>(null);
  const transformRef = useRef(d3.zoomIdentity);
  const fittedRef = useRef(false);
  const fitKeyRef = useRef("");
  const [size, setSize] = useState({ width: 720, height: 560 });
  const [hover, setHover] = useState<{ name: string; detail: string; x: number; y: number } | null>(null);

  const datum = useMemo(
    () => toFaultTreeDatum(tree, analysis, injections, collapsed),
    [tree, analysis, injections, collapsed],
  );
  const heat = useMemo(() => affectedIds(tree, analysis, injections), [tree, analysis, injections]);

  useEffect(() => {
    const host = hostRef.current;
    if (!host) return;
    const observer = new ResizeObserver(() => {
      const box = host.getBoundingClientRect();
      if (box.width > 0 && box.height > 0) {
        setSize({ width: box.width, height: box.height });
      }
    });
    observer.observe(host);
    return () => observer.disconnect();
  }, []);

  useEffect(() => {
    const svgEl = svgRef.current;
    if (!svgEl) return;
    const svg = d3.select(svgEl);
    svg.selectAll("*").remove();

    const defs = svg.append("defs");
    const glowCrit = defs.append("filter").attr("id", "ft-glow-crit").attr("x", "-40%").attr("y", "-40%").attr("width", "180%").attr("height", "180%");
    glowCrit.append("feGaussianBlur").attr("stdDeviation", 3.4).attr("result", "blur");
    const mergeCrit = glowCrit.append("feMerge");
    mergeCrit.append("feMergeNode").attr("in", "blur");
    mergeCrit.append("feMergeNode").attr("in", "SourceGraphic");
    const glowWarn = defs.append("filter").attr("id", "ft-glow-warn").attr("x", "-40%").attr("y", "-40%").attr("width", "180%").attr("height", "180%");
    glowWarn.append("feGaussianBlur").attr("stdDeviation", 2.6).attr("result", "blur");
    const mergeWarn = glowWarn.append("feMerge");
    mergeWarn.append("feMergeNode").attr("in", "blur");
    mergeWarn.append("feMergeNode").attr("in", "SourceGraphic");

    const rootG = svg.append("g").attr("class", "ft-tree-root");
    const linkG = rootG.append("g").attr("class", "ft-links");
    const nodeG = rootG.append("g").attr("class", "ft-nodes");

    const hierarchy = d3.hierarchy(datum, (node) => node.children);
    const layout =
      orientation === "ltr"
        ? d3.tree<FaultTreeDatum>().nodeSize([NODE_H + 22, GATE_W + 92])
        : d3.tree<FaultTreeDatum>().nodeSize([GATE_W + 28, NODE_H + 96]);
    const laid = layout(hierarchy) as LaidOut;

    const duration = prefersReducedMotion() ? 0 : 280;

    const links = linkG
      .selectAll<SVGPathElement, d3.HierarchyPointLink<FaultTreeDatum>>("path")
      .data(laid.links(), (link) => `${link.source.data.id}->${link.target.data.id}`)
      .join("path")
      .attr("fill", "none")
      .attr("stroke-linecap", "round")
      .attr("d", (link) => linkPath(orientation, link.source as LaidOut, link.target as LaidOut));

    links
      .attr("stroke", (link) => {
        const targetTone = nodeTone(link.target.data, heat.failed, heat.degraded);
        const sourceTone = nodeTone(link.source.data, heat.failed, heat.degraded);
        if (targetTone === "critical" && sourceTone === "critical") return "#f87171";
        if (targetTone !== "idle" || sourceTone !== "idle") return "#e2a43a";
        return "rgba(148, 163, 184, 0.42)";
      })
      .attr("stroke-width", (link) => {
        const tone = nodeTone(link.target.data, heat.failed, heat.degraded);
        return tone === "idle" ? 1.35 : 2.35;
      })
      .attr("filter", (link) => {
        const tone = nodeTone(link.target.data, heat.failed, heat.degraded);
        if (tone === "critical") return "url(#ft-glow-crit)";
        if (tone === "warn") return "url(#ft-glow-warn)";
        return null;
      })
      .attr("opacity", 0)
      .transition()
      .duration(duration)
      .attr("opacity", 1);

    const nodes = nodeG
      .selectAll<SVGGElement, LaidOut>("g.ft-svg-node")
      .data(laid.descendants(), (node) => node.data.id)
      .join("g")
      .attr("class", "ft-svg-node")
      .attr("transform", (node) => (orientation === "ltr" ? `translate(${node.y},${node.x})` : `translate(${node.x},${node.y})`))
      .style("cursor", "pointer");

    nodes.each(function drawNode(node) {
      const g = d3.select(this);
      const datumNode = node.data;
      const tone = nodeTone(datumNode, heat.failed, heat.degraded);
      const selected = datumNode.id === selectedId;
      const stroke = selected ? "#5cb8e4" : tone === "critical" ? "#f87171" : tone === "warn" ? "#e2a43a" : "rgba(245,245,245,0.18)";
      const fill = tone === "critical" ? "rgba(248,113,113,0.16)" : tone === "warn" ? "rgba(226,164,58,0.14)" : "#10141b";
      const filter = tone === "critical" ? "url(#ft-glow-crit)" : tone === "warn" ? "url(#ft-glow-warn)" : null;

      if (datumNode.kind === "gate") {
        const w = GATE_W;
        const h = GATE_H;
        g.append("rect")
          .attr("x", -w / 2)
          .attr("y", -h / 2)
          .attr("width", w)
          .attr("height", h)
          .attr("rx", 8)
          .attr("fill", fill)
          .attr("stroke", stroke)
          .attr("stroke-width", selected ? 1.8 : 1.15)
          .attr("filter", filter);

        const glyph = g.append("g").attr("transform", `translate(${-w / 2 + 16},${0})`);
        if (datumNode.gate === "AND" || datumNode.gate === "K_OF_N") {
          glyph
            .append("path")
            .attr("d", "M-8,8 L-8,-2 A8,8 0 0 1 8,-2 L8,8 Z")
            .attr("fill", "none")
            .attr("stroke", tone === "critical" ? "#f87171" : "#5cb8e4")
            .attr("stroke-width", 1.4);
        } else {
          glyph
            .append("path")
            .attr("d", "M-8,8 Q0,1 8,8 L8,-4 Q0,-10 -8,-4 Z")
            .attr("fill", "none")
            .attr("stroke", tone === "critical" ? "#f87171" : "#5cb8e4")
            .attr("stroke-width", 1.4);
        }

        g.append("text")
          .attr("x", -w / 2 + 30)
          .attr("y", -4)
          .attr("fill", "#e2e8f0")
          .attr("font-family", "Barlow, sans-serif")
          .attr("font-size", 12)
          .attr("font-weight", 600)
          .text(datumNode.name.length > 22 ? `${datumNode.name.slice(0, 21)}…` : datumNode.name);

        g.append("text")
          .attr("x", -w / 2 + 30)
          .attr("y", 11)
          .attr("fill", "#94a3b8")
          .attr("font-family", "Fragment Mono, monospace")
          .attr("font-size", 9.5)
          .text(`${gateBadge(datumNode)} · ${formatProbability(datumNode.p)}`);

        if ((datumNode.childCount ?? 0) > 0) {
          const toggle = g
            .append("g")
            .attr("class", "ft-toggle-hit")
            .attr("transform", `translate(${w / 2 - 20},0)`)
            .style("cursor", "pointer");
          toggle
            .append("rect")
            .attr("x", -14)
            .attr("y", -10)
            .attr("width", 28)
            .attr("height", 20)
            .attr("rx", 6)
            .attr("fill", datumNode.collapsed ? "rgba(92,184,228,0.16)" : "rgba(245,245,245,0.06)")
            .attr("stroke", datumNode.collapsed ? "rgba(92,184,228,0.55)" : "rgba(245,245,245,0.2)");
          toggle
            .append("text")
            .attr("text-anchor", "middle")
            .attr("y", 3.5)
            .attr("fill", datumNode.collapsed ? "#bae6fd" : "#cbd5e1")
            .attr("font-family", "Fragment Mono, monospace")
            .attr("font-size", 9.5)
            .attr("font-weight", 600)
            .text(datumNode.collapsed ? `+${datumNode.childCount}` : "−");
        }
      } else {
        const w = NODE_W;
        const h = NODE_H;
        g.append("rect")
          .attr("x", -w / 2)
          .attr("y", -h / 2)
          .attr("width", w)
          .attr("height", h)
          .attr("rx", 16)
          .attr("fill", fill)
          .attr("stroke", stroke)
          .attr("stroke-width", selected ? 1.8 : 1.1)
          .attr("filter", filter);

        g.append("text")
          .attr("x", -w / 2 + 12)
          .attr("y", -2)
          .attr("fill", "#e2e8f0")
          .attr("font-family", "Barlow, sans-serif")
          .attr("font-size", 11.5)
          .text(datumNode.name.length > 18 ? `${datumNode.name.slice(0, 17)}…` : datumNode.name);

        g.append("text")
          .attr("x", -w / 2 + 12)
          .attr("y", 12)
          .attr("fill", "#94a3b8")
          .attr("font-family", "Fragment Mono, monospace")
          .attr("font-size", 9.5)
          .text(formatProbability(datumNode.p));

        const fail = g
          .append("g")
          .attr("class", "ft-force-hit")
          .attr("transform", `translate(${w / 2 - 22},0)`)
          .style("cursor", "pointer");
        fail
          .append("rect")
          .attr("x", -14)
          .attr("y", -9)
          .attr("width", 28)
          .attr("height", 18)
          .attr("rx", 9)
          .attr("fill", datumNode.failed ? "rgba(248,113,113,0.28)" : "rgba(245,245,245,0.06)")
          .attr("stroke", datumNode.failed ? "#f87171" : "rgba(245,245,245,0.18)");
        fail
          .append("text")
          .attr("text-anchor", "middle")
          .attr("y", 3.5)
          .attr("fill", datumNode.failed ? "#fecaca" : "#cbd5e1")
          .attr("font-family", "Fragment Mono, monospace")
          .attr("font-size", 8.5)
          .text(datumNode.failed ? "CLR" : "FAIL");
      }
    });

    nodes
      .on("mouseenter", function onEnter(event, node) {
        const box = hostRef.current?.getBoundingClientRect();
        if (!box) return;
        setHover({
          name: node.data.name,
          detail:
            node.data.kind === "gate"
              ? `${gateBadge(node.data)} gate · P = ${formatProbability(node.data.p)}`
              : `Basic event · p = ${formatProbability(node.data.p)}`,
          x: event.clientX - box.left + 12,
          y: event.clientY - box.top + 12,
        });
      })
      .on("mousemove", function onMove(event) {
        const box = hostRef.current?.getBoundingClientRect();
        if (!box) return;
        setHover((current) => (current ? { ...current, x: event.clientX - box.left + 12, y: event.clientY - box.top + 12 } : current));
      })
      .on("mouseleave", () => setHover(null))
      .on("click", (event, node) => {
        event.stopPropagation();
        setHover(null);
        const target = event.target as Element | null;
        if (target?.closest(".ft-force-hit") && node.data.kind === "basic") {
          onForce(node.data.id);
          onSelect(node.data.id);
          return;
        }
        if (target?.closest(".ft-toggle-hit") && node.data.kind === "gate") {
          onToggle(node.data.id);
          onSelect(node.data.id);
          return;
        }
        onSelect(node.data.id);
      });

    const zoom = d3
      .zoom<SVGSVGElement, unknown>()
      .scaleExtent([0.22, 3.2])
      .on("zoom", (event) => {
        transformRef.current = event.transform;
        rootG.attr("transform", event.transform.toString());
      });
    svg.call(zoom);
    svg.on("dblclick.zoom", null);
    zoomRef.current = zoom;

    const computeFitTransform = (bounds: DOMRect, width: number, height: number, maxScale: number) => {
      const rawScale = 0.9 / Math.max(bounds.width / width, bounds.height / height);
      const clamped = Math.max(MIN_FIT_SCALE, Math.min(maxScale, rawScale));
      let tx = width / 2 - clamped * (bounds.x + bounds.width / 2);
      let ty = height / 2 - clamped * (bounds.y + bounds.height / 2);
      if (rawScale < MIN_FIT_SCALE) {
        if (orientation === "ltr") {
          tx = 28 - clamped * bounds.x;
        } else {
          ty = 28 - clamped * bounds.y;
        }
      }
      return d3.zoomIdentity.translate(tx, ty).scale(clamped);
    };

    const fit = () => {
      const host = hostRef.current;
      const rootNode = rootG.node();
      if (!host || !rootNode) return;
      const width = host.clientWidth || size.width;
      const height = host.clientHeight || size.height;
      const bounds = rootNode.getBBox();
      if (!(bounds.width > 0 && bounds.height > 0 && width > 0 && height > 0)) return;
      const next = computeFitTransform(bounds, width, height, 1.25);
      svg.call(zoom.transform, next);
      fittedRef.current = true;
    };

    const fitKey = `${orientation}:${size.width}x${size.height}:${Object.keys(collapsed).filter((id) => collapsed[id]).sort().join(",")}`;
    if (fitKeyRef.current !== fitKey) {
      fittedRef.current = false;
      fitKeyRef.current = fitKey;
    }

    if (!fittedRef.current) {
      requestAnimationFrame(() => requestAnimationFrame(fit));
    } else {
      rootG.attr("transform", transformRef.current.toString());
      svg.call(zoom.transform, transformRef.current);
    }

    svg.on("click.fit-bg", () => setHover(null));

    return () => {
      svg.on(".zoom", null);
    };
  }, [datum, heat, orientation, selectedId, size, onForce, onSelect, onToggle]);

  function zoomBy(factor: number) {
    const svgEl = svgRef.current;
    const zoom = zoomRef.current;
    if (!svgEl || !zoom) return;
    d3.select(svgEl).transition().duration(prefersReducedMotion() ? 0 : 160).call(zoom.scaleBy, factor);
  }

  function fitView() {
    fittedRef.current = false;
    const svgEl = svgRef.current;
    if (!svgEl) return;
    const svg = d3.select(svgEl);
    const rootG = svg.select<SVGGElement>("g.ft-tree-root");
    const zoom = zoomRef.current;
    const rootNode = rootG.node();
    if (!rootNode || !zoom) return;
    const bounds = rootNode.getBBox();
    if (!(bounds.width > 0 && bounds.height > 0)) return;
    const rawScale = 0.92 / Math.max(bounds.width / size.width, bounds.height / size.height);
    const scale = Math.max(MIN_FIT_SCALE, Math.min(1.15, rawScale));
    let tx = size.width / 2 - scale * (bounds.x + bounds.width / 2);
    let ty = size.height / 2 - scale * (bounds.y + bounds.height / 2);
    if (rawScale < MIN_FIT_SCALE) {
      if (orientation === "ltr") tx = 28 - scale * bounds.x;
      else ty = 28 - scale * bounds.y;
    }
    svg
      .transition()
      .duration(prefersReducedMotion() ? 0 : 220)
      .call(zoom.transform, d3.zoomIdentity.translate(tx, ty).scale(scale));
    fittedRef.current = true;
  }

  return (
    <div ref={hostRef} className="relative h-full min-h-[520px] w-full overflow-hidden">
      <svg
        ref={svgRef}
        className="block h-full w-full touch-none"
        role="img"
        aria-label="Interactive fault tree"
      />

      {hover ? (
        <div
          className="pointer-events-none absolute z-20 max-w-[240px] rounded-md border border-[rgba(245,245,245,0.22)] bg-[rgba(16,20,27,0.92)] px-2.5 py-1.5 shadow-[0_12px_28px_rgba(0,0,0,0.45)] backdrop-blur-[14px]"
          style={{ left: hover.x, top: hover.y }}
          role="status"
        >
          <strong className="block text-[12px] font-semibold text-[#f5f5f5]">{hover.name}</strong>
          <span className="font-mono text-[11px] tabular-nums text-[#94a3b8]">{hover.detail}</span>
        </div>
      ) : null}

      <div className="absolute bottom-3 left-3 z-20 flex flex-col gap-1" aria-label="Fault tree camera controls">
        <button
          type="button"
          className="inline-flex h-8 w-8 items-center justify-center rounded-md border border-[rgba(245,245,245,0.11)] bg-[rgba(16,20,27,0.88)] text-[#e2e8f0] backdrop-blur-[14px] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5]"
          aria-label="Zoom in"
          onClick={() => zoomBy(1.28)}
        >
          <Plus size={14} strokeWidth={1.8} />
        </button>
        <button
          type="button"
          className="inline-flex h-8 w-8 items-center justify-center rounded-md border border-[rgba(245,245,245,0.11)] bg-[rgba(16,20,27,0.88)] text-[#e2e8f0] backdrop-blur-[14px] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5]"
          aria-label="Zoom out"
          onClick={() => zoomBy(1 / 1.28)}
        >
          <Minus size={14} strokeWidth={1.8} />
        </button>
        <button
          type="button"
          className="inline-flex h-8 w-8 items-center justify-center rounded-md border border-[rgba(245,245,245,0.11)] bg-[rgba(16,20,27,0.88)] text-[#e2e8f0] backdrop-blur-[14px] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5]"
          aria-label="Fit tree"
          onClick={fitView}
        >
          <Maximize2 size={13} strokeWidth={1.8} />
        </button>
      </div>
    </div>
  );
}
