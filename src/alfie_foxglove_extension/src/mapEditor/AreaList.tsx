// The Map Editor's side list: the rooms and no-go zones, and what can be done
// with the selected one.

import { ReactElement, useEffect, useRef, useState } from "react";

import { Area, ownName, signedArea, tidyName } from "./areas";
import { areaColor } from "./drawAreas";

export type AreaListProps = {
  areas: readonly Area[];
  selected: number | undefined;
  problems: ReadonlyMap<number, string>;
  /** The area whose name field takes the focus (just drawn). */
  naming: number | undefined;
  /** Why Alfie can't be sent anywhere from here, or undefined. */
  noGo: string | undefined;
  placingSpot: boolean;
  onNamed: () => void;
  onSelect: (id: number) => void;
  onRename: (id: number, name: string) => void;
  onDelete: (id: number) => void;
  onPlaceSpot: (id: number) => void;
  onClearSpot: (id: number) => void;
  onGo: (name: string) => void;
};

function NameField({
  area,
  focus,
  onFocused,
  onRename,
}: {
  area: Area;
  focus: boolean;
  onFocused: () => void;
  onRename: (name: string) => void;
}): ReactElement {
  const [text, setText] = useState(area.name);
  const ref = useRef<HTMLInputElement>(null);
  useEffect(() => {
    setText(area.name);
  }, [area.name, area.id]);
  useEffect(() => {
    if (focus) {
      ref.current?.focus();
      ref.current?.select();
      onFocused();
    }
  }, [focus, onFocused]);
  const commit = () => {
    // As the robot will store it, and as he will understand it.
    const name = tidyName(area.kind, text);
    setText(name);
    if (name !== area.name) {
      onRename(name);
    }
  };
  return (
    <input
      ref={ref}
      className="me-name"
      value={text}
      placeholder={area.kind === "room" ? "Name, or several: den, family room" : "Zone name"}
      title={
        area.kind === "room"
          ? "Separate several names with commas. Alfie understands all of them and says the first."
          : undefined
      }
      onChange={(e) => {
        setText(e.target.value);
      }}
      onBlur={commit}
      onKeyDown={(e) => {
        if (e.key === "Enter") {
          e.currentTarget.blur();
        }
        e.stopPropagation();
      }}
    />
  );
}

export function AreaList(props: AreaListProps): ReactElement {
  const { areas, selected, problems, naming, noGo, placingSpot } = props;
  const section = (kind: Area["kind"], title: string, empty: string) => {
    const list = areas.filter((a) => a.kind === kind);
    return (
      <div className="me-section">
        <h4>{title}</h4>
        {list.length === 0 && <p className="me-muted">{empty}</p>}
        {list.map((a) => {
          const sel = a.id === selected;
          const problem = problems.get(a.id);
          return (
            <div key={a.id} className={`me-area${sel ? " on" : ""}`}>
              <button
                className="me-area-row"
                onClick={() => {
                  props.onSelect(a.id);
                }}
              >
                <i style={{ background: `rgb(${areaColor(a, areas)})` }} />
                <span className="me-area-name">{a.name === "" ? "(no name)" : a.name}</span>
                <span className="me-muted">{Math.abs(signedArea(a.points)).toFixed(1)} m²</span>
              </button>
              {problem != undefined && <div className="me-problem">{problem}</div>}
              {sel && (
                <div className="me-area-body">
                  <NameField
                    area={a}
                    focus={naming === a.id}
                    onFocused={props.onNamed}
                    onRename={(name) => {
                      props.onRename(a.id, name);
                    }}
                  />
                  <div className="me-area-btns">
                    {a.kind === "room" && (
                      <>
                        <button
                          className="me-btn primary"
                          disabled={noGo != undefined}
                          title={noGo ?? `Send Alfie to the ${ownName(a)}`}
                          onClick={() => {
                            props.onGo(ownName(a));
                          }}
                        >
                          Go
                        </button>
                        <button
                          className={`me-btn${placingSpot ? " on" : ""}`}
                          title="Where to stand in this room: press on the map and drag the way he should face. Without one he stops about a metre in from where he enters."
                          onClick={() => {
                            props.onPlaceSpot(a.id);
                          }}
                        >
                          {a.spot ? "Move spot" : "Set spot"}
                        </button>
                        {a.spot && (
                          <button
                            className="me-btn"
                            title="Let him pick where to stand"
                            onClick={() => {
                              props.onClearSpot(a.id);
                            }}
                          >
                            Clear spot
                          </button>
                        )}
                      </>
                    )}
                    <button
                      className="me-btn"
                      title="Delete (Del); undo brings it back"
                      onClick={() => {
                        props.onDelete(a.id);
                      }}
                    >
                      Delete
                    </button>
                  </div>
                </div>
              )}
            </div>
          );
        })}
      </div>
    );
  };
  return (
    <>
      {section("room", "Rooms", "None yet. Pick Room, then Outline or Box, and draw one.")}
      {section("zone", "No-go zones", "None. Pick No-go, then Outline or Box.")}
    </>
  );
}
