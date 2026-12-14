import { createContext, useContext, useEffect, useRef, useState } from 'react';
import type { ReactNode } from 'react';
import { VideoOff, X } from 'lucide-react';

export function Dot({ tone = 'neutral' }: { tone?: string }) {
  return <span className={`dot ${tone}`} aria-hidden="true" />;
}

export function Badge({ children, tone = 'neutral' }: { children: ReactNode; tone?: string }) {
  return <span className={`badge ${tone}`}><Dot tone={tone} />{children}</span>;
}

export function PanelTitle({ icon, title, children }: { icon: ReactNode; title: string; children?: ReactNode }) {
  return (
    <header className="panel-header">
      <div className="panel-heading"><span className="panel-icon">{icon}</span><h2>{title}</h2></div>
      {children}
    </header>
  );
}

export const CameraConnected = createContext(true);

export function CameraImage({ url, alt }: { url: string; alt: string }) {
  const connected = useContext(CameraConnected);
  const [failed, setFailed] = useState(false);
  const [loaded, setLoaded] = useState(false);
  const attempt = useRef(0);

  useEffect(() => {
    // Chrome can reuse the final MJPEG frame after a graceful EOF without
    // firing an image error. Reconnect with a fresh URL on the next session.
    if (!connected) {
      attempt.current += 1;
      setLoaded(false);
      setFailed(false);
      return;
    }
    if (!failed) return;
    const retry = window.setTimeout(() => {
      attempt.current += 1;
      setFailed(false);
    }, 2500);
    return () => window.clearTimeout(retry);
  }, [connected, failed]);

  if (!connected) {
    return <span className="feed-placeholder"><VideoOff size={20} />Camera offline</span>;
  }

  return (
    <>
      {(!loaded || failed) && (
        <span className="feed-placeholder"><VideoOff size={20} /><span>{failed ? 'Reconnecting to camera' : 'Connecting to camera'}</span></span>
      )}
      {!failed && (
        <img
          className="camera-image"
          src={attempt.current ? `${url}${url.includes('?') ? '&' : '?'}retry=${attempt.current}` : url}
          alt={alt}
          onLoad={() => setLoaded(true)}
          onError={() => { setLoaded(false); setFailed(true); }}
        />
      )}
    </>
  );
}

export function ExpandedFeed({ url, label, close, wide = false }: { url: string; label: string; close: () => void; wide?: boolean }) {
  const dialog = useRef<HTMLDialogElement>(null);
  useEffect(() => {
    const element = dialog.current;
    element?.showModal?.();
    return () => element?.close?.();
  }, []);

  return (
    <dialog ref={dialog} className={`feed-dialog${wide ? ' relay-dialog' : ''}`} onCancel={close} aria-label={label}>
      <header><h2>{label}</h2><button className="icon-button" type="button" onClick={close} aria-label="Close expanded camera"><X size={20} /></button></header>
      <div className="feed-frame"><CameraImage url={url} alt={label} /></div>
    </dialog>
  );
}

export function ProgressBar({ progress, label }: { progress: number; label: string }) {
  const percentage = Math.round(Math.min(1, Math.max(0, progress)) * 100);
  return (
    <div className="progress-bar" role="progressbar" aria-label={label} aria-valuemin={0} aria-valuemax={100} aria-valuenow={percentage}>
      <span style={{ width: `${percentage}%` }} />
    </div>
  );
}
