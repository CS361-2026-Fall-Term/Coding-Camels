"""Visual marker for the missing person shown in debug mode."""
from panda3d.core import NodePath, LColor, BitMask32

class PersonMarker:
    def __init__(self, render, person_node, main_camera_mask):
        self.render = render
        self.person_node = person_node
        self.enabled = False

        # Create a bright marker node (e.g. a small sphere or cone indicator)
        self.marker_np = render.attachNewNode("PersonDebugMarker")
        # Load a simple shape or create a card/model, or load sphere.obj
        # For simplicity, we can load assets/sphere.obj or attach a simple model
                # Fallback using CardMaker or a simple line/box if model loading fails
        from panda3d.core import CardMaker
        cm = CardMaker("person-marker-card")
        cm.setFrame(-15, 15, -15, 15)  # Made larger (15m x 15m)
        self.model = self.marker_np.attachNewNode(cm.generate())
        self.model.setHpr(0, -90, 0)  # Flat facing up
        self.model.setScale(1.0)
        self.model.setColor(1.0, 0.0, 1.0, 1.0)
        self.model.setLightOff()
        self.model.setDepthTest(False)
        self.model.setBin("fixed", 200)
        
        # Hide from main view (camera mask bit 0), but visible on minimap (bit 1) and heatmap (bit 2)
        self.marker_np.hide(BitMask32.bit(0))

        # Position at the person's location
        self.update_position()
        self.marker_np.hide()

    def update_position(self):
        if self.person_node is not None:
            self.marker_np.setPos(self.person_node.getPos(self.render))

    def set_visible(self, visible):
        self.enabled = visible
        self.update_position()
        if visible:
            self.marker_np.show()
        else:
            self.marker_np.hide()

    def destroy(self):
        if self.marker_np:
            self.marker_np.removeNode()