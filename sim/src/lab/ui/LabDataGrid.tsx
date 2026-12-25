import { useEffect, useMemo, useRef, useState, type CSSProperties } from "react";
import {
  CellStyleModule,
  ClientSideRowModelModule,
  ColumnAutoSizeModule,
  CsvExportModule,
  ModuleRegistry,
  NumberFilterModule,
  QuickFilterModule,
  RowAutoHeightModule,
  RowStyleModule,
  TextFilterModule,
  ValidationModule,
  themeQuartz,
  type ColDef,
  type GetRowIdParams,
  type GridApi,
  type RowClassParams,
} from "ag-grid-community";
import { AgGridReact } from "ag-grid-react";

let communityModulesRegistered = false;

function ensureCommunityModules() {
  if (communityModulesRegistered) return;
  const modules = [
    ClientSideRowModelModule,
    TextFilterModule,
    NumberFilterModule,
    QuickFilterModule,
    CsvExportModule,
    ColumnAutoSizeModule,
    RowAutoHeightModule,
    RowStyleModule,
    CellStyleModule,
  ];
  if (import.meta.env?.DEV) modules.push(ValidationModule);
  ModuleRegistry.registerModules(modules);
  communityModulesRegistered = true;
}

export type LabGridColumn<T> = ColDef<T>;

export type LabDataGridProps<T extends object> = {
  rowData: T[];
  columnDefs: LabGridColumn<T>[];
  className?: string;
  floatingFilters?: boolean;
  quickFilter?: boolean;
  csvExport?: boolean;
  csvFileName?: string;
  onRowClick?: (row: T) => void;
  getRowId?: (row: T) => string;
  selectedRowId?: string | null;
  rowHeight?: number;
  autoHeight?: boolean;
  emptyMessage?: string;
  ariaLabel?: string;
  getRowClass?: (row: T) => string | undefined;
};

const LAB_GRID_THEME = themeQuartz.withParams({
  backgroundColor: "#0a0c10",
  foregroundColor: "#f5f5f5",
  headerBackgroundColor: "#10141b",
  headerTextColor: "#94a3b8",
  borderColor: "rgba(245,245,245,0.11)",
  rowHoverColor: "rgba(92,184,228,0.08)",
  selectedRowBackgroundColor: "rgba(92,184,228,0.14)",
  accentColor: "#5cb8e4",
  fontFamily: "Barlow, sans-serif",
  headerFontFamily: "Fragment Mono, monospace",
  headerFontSize: 11,
  fontSize: 13,
  browserColorScheme: "dark",
  chromeBackgroundColor: "#10141b",
  dataBackgroundColor: "#0a0c10",
  oddRowBackgroundColor: "#0a0c10",
  inputBackgroundColor: "#161b24",
  menuBackgroundColor: "#10141b",
  wrapperBorderRadius: 10,
});

const LARGE_TABLE_HEIGHT = "clamp(420px, 60vh, 680px)";
const SMALL_TABLE_ROW_CAP = 15;

const TOOLBAR_INPUT: CSSProperties = {
  height: 36,
  minWidth: 180,
  flex: 1,
  borderRadius: 6,
  border: "1px solid rgba(245,245,245,0.11)",
  background: "#161b24",
  color: "#e2e8f0",
  padding: "0 10px",
  outline: "none",
};

const TOOLBAR_BUTTON: CSSProperties = {
  height: 36,
  borderRadius: 6,
  border: "1px solid rgba(245,245,245,0.11)",
  background: "#161b24",
  color: "#e2e8f0",
  padding: "0 10px",
  fontSize: 12,
  cursor: "pointer",
};

export function LabDataGrid<T extends object>({
  rowData,
  columnDefs,
  className,
  floatingFilters = false,
  quickFilter = false,
  csvExport = false,
  csvFileName = "lab-table.csv",
  onRowClick,
  getRowId,
  selectedRowId = null,
  rowHeight,
  autoHeight,
  emptyMessage = "No rows match the current filters.",
  ariaLabel,
  getRowClass,
}: LabDataGridProps<T>) {
  ensureCommunityModules();
  const hostRef = useRef<HTMLDivElement | null>(null);
  const apiRef = useRef<GridApi<T> | null>(null);
  const onRowClickRef = useRef(onRowClick);
  onRowClickRef.current = onRowClick;
  const [quickFilterText, setQuickFilterText] = useState("");
  const useAutoHeight = autoHeight ?? rowData.length < SMALL_TABLE_ROW_CAP;
  const showToolbar = quickFilter || csvExport;

  useEffect(() => {
    const el = hostRef.current;
    if (!el) return;
    const stopSpaceScroll = (event: KeyboardEvent) => {
      if (!onRowClickRef.current || event.key !== " ") return;
      const target = event.target as HTMLElement | null;
      if (!target || target.closest("button, a, input, select, textarea")) return;
      if (target.closest(".ag-cell")) event.preventDefault();
    };
    el.addEventListener("keypress", stopSpaceScroll, { capture: true });
    return () => el.removeEventListener("keypress", stopSpaceScroll, { capture: true });
  }, []);

  const defaultColDef = useMemo<ColDef<T>>(
    () => ({
      sortable: true,
      resizable: true,
      filter: floatingFilters,
      floatingFilter: floatingFilters,
      flex: 1,
      minWidth: 108,
      suppressHeaderMenuButton: true,
      suppressKeyboardEvent: (params) => {
        const handler = onRowClickRef.current;
        if (!handler || !params.data) return false;
        const key = params.event.key;
        if (key !== "Enter" && key !== " ") return false;
        const target = params.event.target as HTMLElement | null;
        if (target && target.closest("button, a, input, select, textarea")) return false;
        params.event.preventDefault();
        handler(params.data);
        return true;
      },
    }),
    [floatingFilters],
  );

  const wrapperClass = ["ls-table-wrap", "lab-data-grid", className, onRowClick ? "is-clickable" : ""]
    .filter(Boolean)
    .join(" ");

  return (
    <div
      ref={hostRef}
      className={wrapperClass}
      aria-label={ariaLabel}
      style={{
        width: "100%",
        maxWidth: "none",
        minWidth: 0,
        height: useAutoHeight ? undefined : LARGE_TABLE_HEIGHT,
        display: "flex",
        flexDirection: "column",
        overflow: "hidden",
        background: "#0a0c10",
        fontFamily: "Barlow, sans-serif",
      }}
    >
      <style>{`
        .lab-data-grid .ag-root-wrapper { border: none; }
        .lab-data-grid.is-clickable .ag-row { cursor: pointer; }
        .lab-data-grid .ag-row.is-selected { background: rgba(92,184,228,0.14); }
        .lab-data-grid .ag-row.is-fail { background: rgba(226,164,58,0.08); }
        .lab-data-grid .ag-cell { display: flex; align-items: center; }
        .lab-data-grid .ag-cell:focus-visible,
        .lab-data-grid .ag-cell.ag-cell-focus:focus-visible,
        .lab-data-grid .ag-header-cell:focus-visible {
          outline: 2px solid #f5f5f5;
          outline-offset: -2px;
        }
        .lab-data-grid .ag-cell-wrapper,
        .lab-data-grid .ag-cell-value { width: 100%; min-width: 0; }
        .lab-data-grid .ag-cell.ls-num,
        .lab-data-grid .ls-num {
          font-family: "Fragment Mono", monospace;
          font-variant-numeric: tabular-nums;
        }
        .lab-data-grid .lab-grid-toolbar input { font-size: 16px; }
        @media (min-width: 768px) {
          .lab-data-grid .lab-grid-toolbar input { font-size: 13px; }
        }
        .lab-data-grid .lab-grid-toolbar input:focus-visible,
        .lab-data-grid .lab-grid-toolbar button:focus-visible {
          outline: 2px solid #f5f5f5;
          outline-offset: 2px;
        }
      `}</style>
      {showToolbar ? (
        <div
          className="lab-grid-toolbar"
          style={{
            display: "flex",
            flexWrap: "wrap",
            alignItems: "center",
            gap: 8,
            padding: "8px 10px",
            borderBottom: "1px solid rgba(245,245,245,0.11)",
            background: "#10141b",
          }}
        >
          {quickFilter ? (
            <input
              type="search"
              value={quickFilterText}
              onChange={(event) => setQuickFilterText(event.target.value)}
              placeholder="Search rows"
              aria-label="Search table rows"
              style={TOOLBAR_INPUT}
            />
          ) : (
            <span style={{ flex: 1 }} />
          )}
          {csvExport ? (
            <button
              type="button"
              aria-label="Export table as CSV"
              style={TOOLBAR_BUTTON}
              onClick={() => {
                void apiRef.current?.exportDataAsCsv({ fileName: csvFileName });
              }}
            >
              Export CSV
            </button>
          ) : null}
        </div>
      ) : null}
      <div
        style={{
          width: "100%",
          flex: useAutoHeight ? undefined : 1,
          minHeight: useAutoHeight ? undefined : 0,
          height: useAutoHeight ? undefined : "100%",
        }}
      >
        <AgGridReact<T>
          theme={LAB_GRID_THEME}
          rowData={rowData}
          columnDefs={columnDefs}
          defaultColDef={defaultColDef}
          quickFilterText={quickFilter ? quickFilterText : undefined}
          domLayout={useAutoHeight ? "autoHeight" : "normal"}
          rowHeight={rowHeight}
          animateRows={false}
          enableCellTextSelection
          overlayNoRowsTemplate={`<span style="color:#94a3b8;font-size:13px">${emptyMessage}</span>`}
          getRowId={
            getRowId
              ? (params: GetRowIdParams<T>) => (params.data ? getRowId(params.data) : "")
              : undefined
          }
          getRowClass={(params: RowClassParams<T>) => {
            if (!params.data) return undefined;
            const classes: string[] = [];
            if (getRowId && selectedRowId && getRowId(params.data) === selectedRowId) classes.push("is-selected");
            const extra = getRowClass?.(params.data);
            if (extra) classes.push(extra);
            return classes.length ? classes.join(" ") : undefined;
          }}
          onGridReady={(event) => {
            apiRef.current = event.api;
          }}
          onRowClicked={(event) => {
            if (!event.data || !onRowClick) return;
            const target = (event.event?.target ?? null) as HTMLElement | null;
            if (target && target.closest("button, a, input, select, textarea")) return;
            const cell = target?.closest<HTMLElement>(".ag-cell");
            if (cell && document.activeElement !== cell) {
              cell.focus({ preventScroll: true });
            }
            onRowClick(event.data);
          }}
        />
      </div>
    </div>
  );
}
