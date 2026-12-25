import { useEffect, useRef } from "react";
import * as echarts from "echarts/core";
import { BarChart, BoxplotChart, HeatmapChart, LineChart, ScatterChart } from "echarts/charts";
import {
  DataZoomComponent,
  GridComponent,
  LegendComponent,
  MarkAreaComponent,
  MarkLineComponent,
  MarkPointComponent,
  TitleComponent,
  TooltipComponent,
  VisualMapComponent,
} from "echarts/components";
import { CanvasRenderer } from "echarts/renderers";
import type { EChartsOption } from "echarts";

echarts.use([
  LineChart,
  BarChart,
  ScatterChart,
  HeatmapChart,
  BoxplotChart,
  GridComponent,
  TitleComponent,
  TooltipComponent,
  LegendComponent,
  MarkLineComponent,
  MarkAreaComponent,
  MarkPointComponent,
  VisualMapComponent,
  DataZoomComponent,
  CanvasRenderer,
]);

export function ChartView({
  option,
  layoutKey,
  sceneKey,
  onScrub,
  onSelect,
}: {
  option: EChartsOption;
  layoutKey?: number;
  sceneKey?: string;
  onScrub?: (time: number) => void;
  onSelect?: (params: unknown) => void;
}) {
  const host = useRef<HTMLDivElement>(null);
  const chart = useRef<echarts.ECharts | null>(null);
  const lastOption = useRef<EChartsOption | null>(null);
  const scrubRef = useRef(onScrub);
  const selectRef = useRef(onSelect);
  scrubRef.current = onScrub;
  selectRef.current = onSelect;

  useEffect(() => {
    if (!host.current) return;
    const instance = echarts.init(host.current);
    chart.current = instance;
    let resizeFrame: number | null = null;
    const resize = () => {
      if (resizeFrame !== null) return;
      resizeFrame = window.requestAnimationFrame(() => {
        resizeFrame = null;
        chart.current?.resize();
      });
    };
    const observer = new ResizeObserver(resize);
    observer.observe(host.current);

    const zr = instance.getZr();
    let dragging = false;

    const scrubAt = (offsetX: number, offsetY: number) => {
      const scrub = scrubRef.current;
      if (!scrub) return;
      if (!instance.containPixel({ gridIndex: 0 }, [offsetX, offsetY])) return;
      const value = instance.convertFromPixel({ xAxisIndex: 0 }, [offsetX, offsetY]);
      const time = Array.isArray(value) ? value[0] : value;
      if (typeof time === "number" && Number.isFinite(time)) scrub(time);
    };

    const down = (event: { offsetX: number; offsetY: number }) => {
      dragging = true;
      scrubAt(event.offsetX, event.offsetY);
    };
    const move = (event: { offsetX: number; offsetY: number }) => {
      if (!dragging) return;
      scrubAt(event.offsetX, event.offsetY);
    };
    const up = () => {
      dragging = false;
    };

    zr.on("mousedown", down);
    zr.on("mousemove", move);
    zr.on("mouseup", up);
    zr.on("globalout", up);

    const picked = (params: unknown) => {
      selectRef.current?.(params);
    };
    instance.on("click", picked);

    return () => {
      if (resizeFrame !== null) window.cancelAnimationFrame(resizeFrame);
      instance.off("click", picked);
      zr.off("mousedown", down);
      zr.off("mousemove", move);
      zr.off("mouseup", up);
      zr.off("globalout", up);
      observer.disconnect();
      instance.dispose();
      chart.current = null;
      lastOption.current = null;
    };
  }, []);

  useEffect(() => {
    if (lastOption.current === option) return;
    lastOption.current = option;
    chart.current?.setOption(option, { replaceMerge: ["xAxis", "yAxis", "series", "tooltip", "legend"], lazyUpdate: false });
  }, [option]);

  useEffect(() => {
    if (!sceneKey || !chart.current) return;
    chart.current.setOption(
      { animation: true, animationDuration: 220, animationEasing: "cubicOut" },
      { notMerge: false, lazyUpdate: true },
    );
  }, [sceneKey]);

  useEffect(() => {
    if (layoutKey === undefined) return;
    chart.current?.resize();
  }, [layoutKey]);

  return <div className={onScrub ? "chart is-scrub" : onSelect ? "chart is-pick" : "chart"} ref={host} />;
}
