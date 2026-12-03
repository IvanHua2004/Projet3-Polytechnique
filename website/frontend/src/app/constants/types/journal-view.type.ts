// The two levels of detail of a mission's event log (R.C.1): its state changes, or every robot's report each second.
export enum JournalView {
  Transitions = 'TRANSITIONS',
  EverySecond = 'EVERY_SECOND',
}
