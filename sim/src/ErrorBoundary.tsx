import { Component, type ErrorInfo, type ReactNode } from "react";
import { visit } from "./route";

type Props = {
  children: ReactNode;
  resetKey: string;
};

type State = {
  error: Error | null;
};

// Catches a throw from a lazy route (WebGL, a chart, a failed import) so the
// top bar stays up and a route change can try the next page.
export class ErrorBoundary extends Component<Props, State> {
  state: State = { error: null };

  static getDerivedStateFromError(error: Error): State {
    return { error };
  }

  componentDidCatch(error: Error, info: ErrorInfo) {
    console.error(
      JSON.stringify({
        ts: new Date().toISOString(),
        level: "error",
        event: "client.route.crash",
        route: this.props.resetKey,
        name: error.name,
        message: error.message.slice(0, 240),
      }),
      info.componentStack,
    );
  }

  componentDidUpdate(prev: Props) {
    if (this.state.error && prev.resetKey !== this.props.resetKey) {
      this.setState({ error: null });
    }
  }

  render() {
    if (!this.state.error) return this.props.children;
    return (
      <div className="route-error" role="alert">
        <p>This page stopped drawing.</p>
        <div className="flex flex-wrap items-center justify-center gap-2">
          <button type="button" onClick={() => this.setState({ error: null })}>
            Try again
          </button>
          <button
            type="button"
            onClick={() => {
              this.setState({ error: null });
              visit("/");
            }}
          >
            Go to Home
          </button>
          <button type="button" onClick={() => window.location.reload()}>
            Reload page
          </button>
        </div>
      </div>
    );
  }
}
