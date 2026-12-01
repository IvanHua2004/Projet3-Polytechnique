import { SemanticCategory } from '@app/constants/types/semantic-category.type';

// One object on the shared map. id is the first robot's own (go2_1:pillar:3) and stays put
// as other robots' sightings join it; detectedBy lists them all.
export interface SemanticObject {
  id: string;
  category: SemanticCategory;
  x: number;
  y: number;
  confidence: number;
  detectedBy: string;
}
