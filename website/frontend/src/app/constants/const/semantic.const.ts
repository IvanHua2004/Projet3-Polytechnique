export type SemanticCategory = 'hazard' | 'pillar' | 'medkit' | 'crate';

export interface SemanticCategoryMeta {
  category: SemanticCategory;
  label: string;
  badge: string;
  color: string;
}

export const SEMANTIC_CATEGORIES: readonly SemanticCategoryMeta[] = [
  { category: 'hazard', label: 'Zone de danger', badge: '!', color: '#ef4444' },
  { category: 'pillar', label: 'Pilier / Balise', badge: 'P', color: '#f59e0b' },
  { category: 'medkit', label: 'Trousse médicale', badge: '+', color: '#22c55e' },
  { category: 'crate', label: 'Caisse', badge: 'C', color: '#3b82f6' },
];

export const SEMANTIC_CATEGORY_MAP = new Map<string, SemanticCategoryMeta>(
  SEMANTIC_CATEGORIES.map((meta) => [meta.category, meta]),
);

export const DEFAULT_SEMANTIC_META: SemanticCategoryMeta = {
  category: 'crate',
  label: 'Objet détecté',
  badge: '?',
  color: '#a855f7',
};
