import { useState } from 'react';
import { View, Text, StyleSheet } from 'react-native';
import { useTheme } from '@/theme';
import { drawnFace, useFaceBoxes } from '@/lib/faceBoxes';

const TONE = '#7CB8FF';
const SHADE = '#18242C';
const LABEL_H = 18;

export function FaceOverlay({ streamId }: { streamId: number }) {
  const { fonts } = useTheme();
  const [box, setBox] = useState({ w: 0, h: 0 });
  const view = useFaceBoxes((s) => s.view);
  const faces = useFaceBoxes((s) => s.faces);
  return (
    <View style={StyleSheet.absoluteFill} pointerEvents="none"
      onLayout={(e) => setBox({ w: e.nativeEvent.layout.width, h: e.nativeEvent.layout.height })}>
      {view === streamId && box.w > 0 && faces.map((f, i) => {
        const d = drawnFace(f);
        const top = d.top * box.h;
        return (
          <View key={i} style={[styles.shade, { left: d.left * box.w - 1.5, top: top - 1.5, width: d.width * box.w + 3, height: d.height * box.h + 3 }]}>
            <View style={styles.tone} />
            <View style={[styles.label, { top: top < LABEL_H + 4 ? 2 : -LABEL_H - 4 }]}>
              <Text style={{ color: TONE, fontFamily: fonts.mono, fontSize: 11.5, fontWeight: '700' }}>{f.s.toFixed(2)}</Text>
            </View>
          </View>
        );
      })}
    </View>
  );
}

const styles = StyleSheet.create({
  shade: { position: 'absolute', borderWidth: 4, borderColor: SHADE, borderRadius: 5 },
  tone: { position: 'absolute', left: -3, top: -3, right: -3, bottom: -3, borderWidth: 2, borderColor: TONE, borderRadius: 4 },
  label: { position: 'absolute', left: -4, height: LABEL_H, paddingHorizontal: 5, justifyContent: 'center', borderRadius: 4, backgroundColor: SHADE },
});
