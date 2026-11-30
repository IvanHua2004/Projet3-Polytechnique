import { SemanticCategory } from '@app/constants/types/semantic-category.type';

export interface SemanticCategoryMeta {
  category: SemanticCategory | 'unknown';
  label: string;
  badge: string;
  color: string;
}

export const SEMANTIC_CATEGORIES: readonly SemanticCategoryMeta[] = [
  { category: 'hazard', label: 'Extincteur', badge: 'E', color: '#ef4444' },
  { category: 'pillar', label: 'Cône de signalisation', badge: '▲', color: '#f97316' },
  { category: 'crate', label: 'Boîte en carton', badge: 'C', color: '#a16207' },
];

export const SEMANTIC_CATEGORY_MAP = new Map<string, SemanticCategoryMeta>(
  SEMANTIC_CATEGORIES.map((meta) => [meta.category, meta]),
);

export const DEFAULT_SEMANTIC_META: SemanticCategoryMeta = {
  category: 'unknown',
  label: 'Objet détecté',
  badge: '?',
  color: '#a855f7',
};

export const SEMANTIC_POSITION_FORMAT = '1.2-2';
export const SEMANTIC_TOOLTIP_FLIP_PERCENT = 22;
export const SEMANTIC_TOOLTIP_EDGE_PERCENT = 18;
