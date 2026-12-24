import type { EChartsOption } from "echarts";
import type { RplNeighborhood, RplNodeKind } from "./rplGraph";

const KIND_COLORS: Record<RplNodeKind, string> = {
  subsystem: "#5cb8e4",
  fault_event: "#e2a43a",
  material: "#7dd3fc",
  mishap: "#f87171",
  standard: "#a78bfa",
  program: "#34d399",
  scene: "#94a3b8",
  launch: "#fb7185",
  vehicle: "#38bdf8",
  family: "#2dd4bf",
  flight: "#fbbf24",
  booster: "#f97316",
  qual_factor: "#c084fc",
  organization: "#67e8f9",
  site: "#86efac",
  citation: "#d6d3d1",
  gap_fill: "#fda4af",
  failure_event: "#f43f5e",
  failure_mode: "#fdba74",
  failure_class: "#fca5a5",
  regime: "#a5b4fc",
  state: "#bef264",
};

const KIND_ORDER: RplNodeKind[] = [
  "subsystem",
  "fault_event",
  "material",
  "mishap",
  "standard",
  "program",
  "scene",
  "launch",
  "vehicle",
  "family",
  "flight",
  "booster",
  "qual_factor",
  "organization",
  "site",
  "citation",
  "gap_fill",
  "failure_event",
  "failure_mode",
  "failure_class",
  "regime",
  "state",
];

const MUTED = "#94a3b8";
const INK = "#e2e8f0";
const PANEL = "rgba(18, 21, 26, 0.96)";
const HAIRLINE = "rgba(180, 206, 216, 0.4)";

function finite(value: number): number {
  return Number.isFinite(value) ? value : 0;
}

export function rplGraphOption(
  subgraph: RplNeighborhood,
  focusId: string,
  layout: "force" | "circular",
): EChartsOption {
  const present = KIND_ORDER.filter((kind) => subgraph.nodes.some((node) => node.kind === kind));
  const categories = present.map((kind) => ({ name: kind }));
  const data = subgraph.nodes.map((node) => {
    const focused = node.id === focusId;
    return {
      id: node.id,
      name: node.label,
      category: Math.max(0, present.indexOf(node.kind)),
      symbolSize: finite(focused ? 28 : subgraph.nodes.length > 80 ? 10 : 16),
      itemStyle: { color: KIND_COLORS[node.kind] ?? MUTED },
      label: {
        show: focused || subgraph.nodes.length <= 18,
        color: INK,
        fontFamily: "Fragment Mono, monospace",
        fontSize: 10,
      },
      value: node.kind,
    };
  });
  const links = subgraph.edges.map((edge) => ({
    source: edge.from,
    target: edge.to,
    name: edge.kind,
    lineStyle: { color: "rgba(180, 206, 216, 0.45)", width: 1 },
  }));

  return {
    backgroundColor: "transparent",
    tooltip: {
      backgroundColor: PANEL,
      borderColor: HAIRLINE,
      textStyle: { color: INK, fontFamily: "Fragment Mono, monospace", fontSize: 11 },
      formatter: (params: unknown) => {
        const item = params as {
          dataType?: string;
          data?: { name?: string; value?: string; source?: string; target?: string };
        };
        if (item.dataType === "edge") {
          return `${item.data?.source ?? ""} to ${item.data?.target ?? ""}<br/>${item.data?.name ?? ""}`;
        }
        return `${item.data?.name ?? ""}<br/>${item.data?.value ?? ""}`;
      },
    },
    legend: {
      top: 4,
      type: "scroll",
      textStyle: { color: MUTED, fontFamily: "Fragment Mono, monospace", fontSize: 10 },
      data: present,
    },
    series: [
      {
        type: "graph",
        layout,
        roam: true,
        zoom: 1,
        center: ["50%", "50%"],
        draggable: layout === "force",
        categories,
        data,
        links,
        label: { position: "right" },
        force:
          layout === "force"
            ? { repulsion: subgraph.nodes.length > 80 ? 90 : 180, edgeLength: 70, gravity: 0.08, friction: 0.6 }
            : undefined,
        circular: layout === "circular" ? { rotateLabel: false } : undefined,
        emphasis: { focus: "adjacency" },
        lineStyle: { curveness: 0.08 },
      },
    ],
  };
}

function walkNumbers(value: unknown): boolean {
  if (typeof value === "number") return !Number.isFinite(value);
  if (Array.isArray(value)) return value.some(walkNumbers);
  if (value && typeof value === "object") return Object.values(value).some(walkNumbers);
  return false;
}

export function chartHasNaN(option: EChartsOption): boolean {
  return walkNumbers(option);
}
